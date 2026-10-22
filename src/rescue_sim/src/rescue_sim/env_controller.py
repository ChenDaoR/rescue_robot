"""环境控制器：唯一的 Gazebo 写入方。

对外提供 /env/command 服务，覆盖运行时 spawn / delete / move / 组操作 /
场景重置 / 目标重摆 / 暂停恢复，并维护 /env/catalog 模型目录。
"""

import json
import math
import os
import threading
import time
from concurrent.futures import ThreadPoolExecutor

import rospkg
import rospy
import yaml
from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import (DeleteModel, GetModelState, SpawnModel,
                             SetModelState)
from geometry_msgs.msg import Point, Pose, Quaternion, Twist
from std_msgs.msg import String
from std_srvs.srv import Empty

from rescue_sim.scene_manager import Pose as ScenePose
from rescue_sim.scene_manager import SceneManager, SpawnSpec
from rescue_sim.srv import EnvCommand, EnvCommandResponse

GAZEBO_SERVICES = (
    '/gazebo/spawn_sdf_model',
    '/gazebo/spawn_urdf_model',
    '/gazebo/delete_model',
    '/gazebo/set_model_state',
    '/gazebo/get_model_state',
    '/gazebo/pause_physics',
    '/gazebo/unpause_physics',
)


def load_yaml(path):
    with open(path, 'r', encoding='utf-8') as handle:
        return yaml.safe_load(handle)


def yaw_to_quaternion(yaw):
    return Quaternion(x=0.0, y=0.0,
                      z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))


def scene_pose_to_msg(pose):
    return Pose(position=Point(x=pose.x, y=pose.y, z=pose.z),
                orientation=yaw_to_quaternion(pose.yaw))


class EnvController(object):
    def __init__(self):
        self.pkg_dir = rospkg.RosPack().get_path('rescue_sim')
        default_config = os.path.join(self.pkg_dir, 'config')

        self.models_cfg = load_yaml(rospy.get_param(
            '~models_config', os.path.join(default_config, 'models.yaml')))
        self.scene_cfg = load_yaml(rospy.get_param(
            '~scene_config', os.path.join(default_config, 'scene.yaml')))
        self.field_cfg = load_yaml(rospy.get_param(
            '~field_config', os.path.join(default_config, 'field_zones.yaml')))
        self.scene = SceneManager(self.scene_cfg, self.models_cfg, self.field_cfg)

        self.robot_name = rospy.get_param('~robot_name', 'rescue_bot')
        self.default_start_zone = int(rospy.get_param('~start_zone', 1))
        self.catalog = {}
        self.sdf_cache = {}
        self.lock = threading.Lock()
        self._sdf_lock = threading.Lock()
        self.epoch = 0
        self.revision = 0
        self.paused = bool(rospy.get_param('~initial_paused', False))
        self._spawn_counter = {}

        self.catalog_pub = rospy.Publisher(
            '/env/catalog', String, queue_size=1, latch=True)
        self.cmd_vel_pub = rospy.Publisher(
            '/cmd_vel', Twist, queue_size=1)

        self.spawn_urdf = rospy.ServiceProxy('/gazebo/spawn_urdf_model', SpawnModel)
        self.set_model_state = rospy.ServiceProxy(
            '/gazebo/set_model_state', SetModelState)
        self.get_model_state = rospy.ServiceProxy(
            '/gazebo/get_model_state', GetModelState)
        self.pause_physics = rospy.ServiceProxy(
            '/gazebo/pause_physics', Empty)
        self.unpause_physics = rospy.ServiceProxy(
            '/gazebo/unpause_physics', Empty)

        self._wait_for_gazebo()
        self.service = rospy.Service(
            '/env/command', EnvCommand, self.handle_command)

        if rospy.get_param('~spawn_on_start', True):
            with self.lock:
                self._reset_scene({'seed': rospy.get_param('~default_seed', 0)})
            self._publish_catalog()
        if not self.paused:
            self._set_paused(False, force=True)

    # ---------------------------------------------------------------- ROS
    def _wait_for_gazebo(self):
        timeout = float(rospy.get_param('~gazebo_timeout', 30.0))
        deadline = time.time() + timeout
        for name in GAZEBO_SERVICES:
            remaining = max(0.1, deadline - time.time())
            try:
                rospy.wait_for_service(name, timeout=remaining)
            except rospy.ROSException:
                rospy.logwarn('env controller wait for service timed out: %s', name)

    def handle_command(self, req):
        with self.lock:
            try:
                names = self._dispatch(req)
            except Exception as exc:  # noqa: BLE001 - 服务边界统一报错
                rospy.logerr('env command failed [%s]: %s', req.command, exc)
                return EnvCommandResponse(
                    success=False, message=str(exc), affected_models=[],
                    scene_epoch=self.epoch, catalog_revision=self.revision)
            if req.command not in ('pause', 'resume'):
                self.revision += 1
            self._publish_catalog()
            return EnvCommandResponse(
                success=True, message='ok', affected_models=names,
                scene_epoch=self.epoch, catalog_revision=self.revision)

    def _dispatch(self, req):
        command = req.command
        if command == 'spawn':
            specs = [self._spec_from_request(req, index)
                     for index in range(max(1, req.count))]
            return self._spawn_specs(specs)
        if command == 'delete':
            self._delete(req.model_name)
            return [req.model_name]
        if command == 'move':
            self._move(req.model_name, req.pose)
            return [req.model_name]
        if command == 'delete_group':
            return self._delete_group(req.group)
        if command == 'reset_scene':
            return self._reset_scene(self._parse_params(req.params_json))
        if command == 'randomize_targets':
            params = self._parse_params(req.params_json)
            return self._randomize_targets(params)
        if command == 'remove_obstacles':
            return self._delete_group('speed_bumps')
        if command == 'restore_obstacles':
            existing = {name for name, rec in self.catalog.items()
                        if rec['group'] == 'speed_bumps'}
            specs = [spec for spec in self.scene.speed_bump_specs()
                     if spec.name not in existing]
            return self._spawn_specs(specs)
        if command == 'pause':
            self._set_paused(True)
            return []
        if command == 'resume':
            self._set_paused(False)
            return []
        raise ValueError('unknown command: %s' % command)

    # ------------------------------------------------------------ catalog
    def _publish_catalog(self):
        payload = {
            'scene_epoch': self.epoch,
            'catalog_revision': self.revision,
            'physics_paused': self.paused,
            'models': list(self.catalog.values()),
        }
        self.catalog_pub.publish(String(data=json.dumps(payload)))

    def _record(self, name, model_type, group, static, pose):
        self.catalog[name] = {
            'name': name,
            'type': model_type,
            'group': group,
            'static': bool(static),
            'pose': [pose.x, pose.y, pose.z, pose.yaw],
        }

    # ------------------------------------------------------------- spawn
    def _spec_from_request(self, req, index):
        template = self.models_cfg['templates'][req.model_type]
        pose = ScenePose(
            x=req.pose.position.x + (0.12 * index if index else 0.0),
            y=req.pose.position.y,
            z=req.pose.position.z or float(template['default_z']),
            yaw=self._yaw_from_msg(req.pose))
        name = req.model_name.strip()
        if not name:
            base = req.model_type
            self._spawn_counter[base] = self._spawn_counter.get(base, 0) + 1
            name = '%s_%d' % (base, self._spawn_counter[base])
        elif index:
            name = '%s_%d' % (name, index)
        return SpawnSpec(name, req.model_type, req.group or template['group'],
                         bool(template.get('static', False)), pose)

    def _spawn_specs(self, specs):
        if not specs:
            return []
        if len(specs) == 1:
            return [specs[0].name] if self._spawn_one(specs[0]) else []
        workers = min(int(rospy.get_param('~spawn_workers', 6)), len(specs))
        with ThreadPoolExecutor(max_workers=workers) as pool:
            results = list(pool.map(self._spawn_one, specs))
        return [spec.name for spec, ok in zip(specs, results) if ok]

    def _spawn_one(self, spec):
        if spec.name in self.catalog:
            rospy.logwarn('model already exists, skip spawn: %s', spec.name)
            return False
        template = self.models_cfg['templates'][spec.model_type]
        sdf = self._load_sdf(spec.model_type, template)
        pose = scene_pose_to_msg(spec.pose)
        # 每个线程使用独立的 ServiceProxy，避免非持久连接被并发复用
        client = rospy.ServiceProxy('/gazebo/spawn_sdf_model', SpawnModel)
        try:
            response = client(
                model_name=spec.name, model_xml=sdf, robot_namespace='',
                initial_pose=pose, reference_frame='world')
        except rospy.ServiceException as exc:
            rospy.logwarn('spawn failed %s: %s', spec.name, exc)
            return False
        if not response.success:
            rospy.logwarn('spawn failed %s: %s', spec.name,
                          response.status_message)
            return False
        self._record(spec.name, spec.model_type, spec.group,
                     spec.static, spec.pose)
        return True

    def _load_sdf(self, model_type, template):
        with self._sdf_lock:
            if model_type in self.sdf_cache:
                return self.sdf_cache[model_type]
            path = os.path.join(self.pkg_dir, 'models',
                                template['dir'], 'model.sdf')
            with open(path, 'r', encoding='utf-8') as handle:
                content = handle.read()
            self.sdf_cache[model_type] = content
            return content

    # ------------------------------------------------------------ delete
    def _delete(self, name):
        if not name:
            raise ValueError('delete requires model_name')
        client = rospy.ServiceProxy('/gazebo/delete_model', DeleteModel)
        try:
            client(model_name=name)
        except rospy.ServiceException as exc:
            rospy.logwarn('delete %s failed: %s', name, exc)
        self.catalog.pop(name, None)

    def _delete_group(self, group):
        names = [name for name, rec in self.catalog.items()
                 if rec['group'] == group]
        if len(names) > 1:
            workers = min(int(rospy.get_param('~spawn_workers', 6)),
                          len(names))
            with ThreadPoolExecutor(max_workers=workers) as pool:
                list(pool.map(self._delete, names))
        else:
            for name in names:
                self._delete(name)
        return names

    # -------------------------------------------------------------- move
    def _move(self, name, pose_msg):
        record = self.catalog.get(name)
        if record is None:
            raise ValueError('unknown model: %s' % name)
        pose = ScenePose(pose_msg.position.x, pose_msg.position.y,
                         pose_msg.position.z, self._yaw_from_msg(pose_msg))
        if record['static']:
            # static 模型不保证能 set_model_state，改为删除后按原位重新生成
            self._delete(name)
            spec = SpawnSpec(name, record['type'], record['group'], True, pose)
            self._spawn_one(spec)
            return
        self._set_dynamic_pose(name, pose)

    def _set_dynamic_pose(self, name, pose):
        client = rospy.ServiceProxy('/gazebo/set_model_state', SetModelState)
        client(ModelState(model_name=name, pose=scene_pose_to_msg(pose),
                          twist=Twist(), reference_frame='world'))
        record = self.catalog.get(name)
        if record is not None:
            self._record(name, record['type'], record['group'], False, pose)

    # ------------------------------------------------------------- reset
    def _reset_scene(self, params):
        specs = self.scene.initial_scene(params.get('seed', 0))
        desired = {spec.name: spec for spec in specs}
        was_paused = self.paused
        if not was_paused:
            self._set_paused(True, force=True)
        try:
            # 只删除不属于本场景的模型；目标与减速带尽量复用
            for name in list(self.catalog):
                record = self.catalog[name]
                if record['group'] in ('obstacles', 'extras'):
                    self._delete(name)
                elif name not in desired:
                    self._delete(name)
            to_spawn = []
            for spec in specs:
                record = self.catalog.get(spec.name)
                if record is None:
                    to_spawn.append(spec)
                elif not record['static']:
                    # 动态目标直接瞬移，避免删除/重建的数百毫秒开销
                    self._set_dynamic_pose(spec.name, spec.pose)
                # static 减速带布局固定，保留原地
            self._spawn_specs(to_spawn)
            self._reset_robot(int(params.get('start_zone',
                                             self.default_start_zone)),
                              bool(params.get('respawn_robot', False)))
        finally:
            if not was_paused and not params.get('keep_paused', False):
                self._set_paused(False, force=True)
        self.epoch += 1
        return [spec.name for spec in specs]

    def _randomize_targets(self, params):
        specs = self.scene.target_specs(params.get('seed', 0))
        to_spawn = []
        affected = []
        for spec in specs:
            if spec.name in self.catalog:
                self._set_dynamic_pose(spec.name, spec.pose)
                affected.append(spec.name)
            else:
                to_spawn.append(spec)
        affected.extend(self._spawn_specs(to_spawn))
        return affected

    def _reset_robot(self, start_zone, respawn):
        zone = self.field_cfg['start_zones'].get(str(start_zone))
        if zone is None:
            raise ValueError('invalid start zone: %s' % start_zone)
        pose = ScenePose(zone['center'][0], zone['center'][1],
                         float(rospy.get_param('~robot_spawn_z', 0.02)),
                         zone['yaw'])
        self._stop_robot_motion()
        if self._model_exists(self.robot_name):
            self.set_model_state(ModelState(
                model_name=self.robot_name,
                pose=scene_pose_to_msg(pose), twist=Twist(),
                reference_frame='world'))
            return
        if respawn:
            urdf = rospy.get_param('/robot_description', '')
            if not urdf:
                rospy.logwarn('respawn_robot requires /robot_description')
                return
            self.spawn_urdf(
                model_name=self.robot_name, model_xml=urdf,
                robot_namespace='', initial_pose=scene_pose_to_msg(pose),
                reference_frame='world')

    def _stop_robot_motion(self):
        stop = Twist()
        for _ in range(4):
            self.cmd_vel_pub.publish(stop)
            time.sleep(0.05)

    # ------------------------------------------------------------- pause
    def _set_paused(self, paused, force=False):
        if paused == self.paused and not force:
            return
        try:
            if paused:
                self.pause_physics()
            else:
                self.unpause_physics()
            self.paused = paused
            rospy.loginfo('physics %s', 'paused' if paused else 'running')
        except rospy.ServiceException as exc:
            rospy.logwarn('toggle pause failed: %s', exc)

    # ------------------------------------------------------------ helpers
    def _model_exists(self, name):
        try:
            response = self.get_model_state(model_name=name)
            return bool(response.success)
        except rospy.ServiceException:
            return False

    @staticmethod
    def _yaw_from_msg(pose_msg):
        q = pose_msg.orientation
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                          1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    @staticmethod
    def _parse_params(raw):
        if not raw:
            return {}
        try:
            value = json.loads(raw)
        except ValueError as exc:
            raise ValueError('params_json is not valid JSON: %s' % exc)
        if not isinstance(value, dict):
            raise ValueError('params_json must be an object')
        return value


def main():
    rospy.init_node('env_controller')
    EnvController()
    rospy.spin()


if __name__ == '__main__':
    main()

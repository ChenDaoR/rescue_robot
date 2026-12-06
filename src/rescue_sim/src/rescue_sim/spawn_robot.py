"""在指定出发区生成救援机器人。"""

import math
import os

import rospkg
import rospy
import yaml
from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import GetModelState, SpawnModel, SetModelState
from geometry_msgs.msg import Point, Pose, Quaternion, Twist


def yaw_to_quaternion(yaw):
    return Quaternion(x=0.0, y=0.0,
                      z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))


def load_field_config():
    package_dir = rospkg.RosPack().get_path('rescue_sim')
    path = rospy.get_param(
        '~field_config', os.path.join(package_dir, 'config', 'field_zones.yaml'))
    with open(path, 'r', encoding='utf-8') as handle:
        return yaml.safe_load(handle)


def main():
    rospy.init_node('spawn_robot')
    field_cfg = load_field_config()
    start_zone = int(rospy.get_param('~start_zone', 1))
    model_name = rospy.get_param('~model_name', 'rescue_bot')
    z = float(rospy.get_param('~z', 0.02))

    zone = field_cfg['start_zones'].get(str(start_zone))
    if zone is None:
        rospy.logfatal('invalid start zone: %s', start_zone)
        return

    pose = Pose(
        position=Point(x=zone['center'][0], y=zone['center'][1], z=z),
        orientation=yaw_to_quaternion(float(zone['yaw'])))

    urdf = rospy.get_param('/robot_description', '')
    if not urdf:
        rospy.logfatal('missing /robot_description')
        return

    try:
        rospy.wait_for_service('/gazebo/spawn_urdf_model', timeout=30.0)
        rospy.wait_for_service('/gazebo/get_model_state', timeout=30.0)
    except rospy.ROSException as exc:
        rospy.logfatal('wait for Gazebo service failed: %s', exc)
        return

    get_state = rospy.ServiceProxy('/gazebo/get_model_state', GetModelState)
    set_state = rospy.ServiceProxy('/gazebo/set_model_state', SetModelState)
    spawn_urdf = rospy.ServiceProxy('/gazebo/spawn_urdf_model', SpawnModel)

    if get_state(model_name=model_name).success:
        rospy.loginfo('robot exists, moving to start zone %d', start_zone)
        set_state(ModelState(model_name=model_name, pose=pose, twist=Twist(),
                             reference_frame='world'))
        return

    response = spawn_urdf(
        model_name=model_name, model_xml=urdf, robot_namespace='',
        initial_pose=pose, reference_frame='world')
    if response.success:
        rospy.loginfo('robot spawned at start zone %d', start_zone)
    else:
        rospy.logerr('robot spawn failed: %s', response.status_message)


if __name__ == '__main__':
    main()

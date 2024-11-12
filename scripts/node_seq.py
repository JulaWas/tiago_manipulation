#!/usr/bin/env python
import subprocess
import rospy
import rospkg

def run_script():
    rospy.init_node('node_seq')
    
    rospack = rospkg.RosPack()
    package_path = rospack.get_path('tiago_manipulation')
    script_path = package_path + '/scripts/run_node_sequence.sh'

    rospy.loginfo('Running script: {}'.format(script_path))
    subprocess.call(['bash', script_path])
    rospy.loginfo('Script finished')

if __name__ == '__main__':
    run_script()

#!/usr/bin/env python
import rospy
from gazebo_msgs.msg import ModelStates
from gazebo_msgs.msg import LinkStates
import csv
import os
import datetime

counter = 0

class RobotTrajectoryRecorder:
    def __init__(self):
        self.name = 'tiago::arm_7_link'
        self.filename = 'tiago_trajectory.csv'
        self.file_exists = os.path.isfile(self.filename)
        self.counter = 0

        self.csv_file = open(self.filename, mode='w')
        self.csv_writer = csv.writer(self.csv_file, delimiter=',', quotechar='"', quoting=csv.QUOTE_MINIMAL)

        self.csv_writer.writerow(['Counter', 'Time', 'X', 'Y', 'Z', 'Linear Velocity X', 'Linear Velocity Y', 'Linear Velocity Z'])
        rospy.loginfo(f"Counter")
        rospy.Subscriber('/gazebo/link_states', LinkStates, self.linkCallback)
        

    def linkCallback(self, data):
        if self.name in data.name:
            tiago_index = data.name.index(self.name)
            tiago_position = data.pose[tiago_index].position
            tiago_velocity = data.twist[tiago_index].linear
            self.counter = self.counter + 1

            now = datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]
            self.csv_writer.writerow([self.counter, now, tiago_position.x, tiago_position.y, tiago_position.z, tiago_velocity.x, tiago_velocity.y, tiago_velocity.z])
            self.csv_file.flush()

            # rospy.loginfo(f"Counter: {self.counter}")
            # rospy.loginfo(f"Time: {now}")
            # rospy.loginfo(f"Position - X: {tiago_position.x}, Y: {tiago_position.y}, Z: {tiago_position.z}")
            # rospy.loginfo(f"Linear Velocity - X: {tiago_velocity.x}, Y: {tiago_velocity.y}, Z: {tiago_velocity.z}")


    def __del__(self):
        self.csv_file.close()


if __name__ == '__main__':
    try:
        rospy.init_node('robot_recorder')
        robot_recorder = RobotTrajectoryRecorder()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass

#!/usr/bin/env python
import rospy
from gazebo_msgs.msg import ModelStates
from gazebo_msgs.msg import LinkStates
import csv
import os
import datetime

counter = 0

class BallTrajectoryRecorder:
    def __init__(self):
        self.ball_name = 'ball'
        self.filename = 'gazebo_ball_position.csv'
        self.file_exists = os.path.isfile(self.filename)
        self.counter = 0

        self.csv_file = open(self.filename, mode='w')
        self.csv_writer = csv.writer(self.csv_file, delimiter=',', quotechar='"', quoting=csv.QUOTE_MINIMAL)

        self.csv_writer.writerow(['Counter', 'Time', 'X', 'Y', 'Z', 'Linear Velocity X', 'Linear Velocity Y', 'Linear Velocity Z'])

        rospy.Subscriber('gazebo/model_states', ModelStates, self.callback)


    def callback(self, data):
        if self.ball_name in data.name:
            ball_index = data.name.index(self.ball_name)
            ball_position = data.pose[ball_index].position
            ball_velocity = data.twist[ball_index].linear
            self.counter = self.counter + 1
            now = datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]
            self.csv_writer.writerow([self.counter, now, ball_position.x, ball_position.y, ball_position.z, ball_velocity.x, ball_velocity.y, ball_velocity.z])
            self.csv_file.flush()

    def __del__(self):
        self.csv_file.close()

if __name__ == '__main__':
    try:
        rospy.init_node('gazebo_ball_recorder')
        recorder = BallTrajectoryRecorder()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass

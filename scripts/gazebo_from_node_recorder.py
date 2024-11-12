#!/usr/bin/env python
import rospy
import csv
import os
import datetime
from geometry_msgs.msg import PointStamped

counter = 0

class BallTrajectoryRecorder:
    def __init__(self):
        self.filename = 'real_position.csv'
        self.file_exists = os.path.isfile(self.filename)
        self.counter = 0

        self.csv_file = open(self.filename, mode='w')
        self.csv_writer = csv.writer(self.csv_file, delimiter=',', quotechar='"', quoting=csv.QUOTE_MINIMAL)

        self.csv_writer.writerow(['Counter', 'Time', 'X', 'Y', 'Z'])

        rospy.Subscriber('gazebo_ball_position', PointStamped, self.callback)


    def callback(self, data):
        ball_position = data.point
        self.counter = self.counter + 1
        now = datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]
        self.csv_writer.writerow([self.counter, now, ball_position.x, ball_position.y, ball_position.z])
        self.csv_file.flush()

    def __del__(self):
        self.csv_file.close()

if __name__ == '__main__':
    try:
        rospy.init_node('gazebo_from_node_recorder')
        recorder = BallTrajectoryRecorder()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass

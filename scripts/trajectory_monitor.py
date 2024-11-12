#!/usr/bin/env python

import rospy
from actionlib_msgs.msg import GoalStatusArray
from control_msgs.msg import FollowJointTrajectoryActionGoal
import os

class TrajectoryMonitor:
    def __init__(self):
        # Ścieżka do pliku logu (możesz zmienić na dowolną)
        self.log_file_path = os.path.expanduser("~/trajectory_monitor.log")
        # Otwórz plik w trybie dopisywania ('a')
        self.log_file = open(self.log_file_path, 'a')
        # Zarejestruj funkcję zamykającą plik przy wyłączaniu węzła
        rospy.on_shutdown(self.shutdown_hook)
        rospy.init_node('trajectory_monitor', anonymous=True)
        rospy.Subscriber('/arm_controller/follow_joint_trajectory/goal', FollowJointTrajectoryActionGoal, self.goal_callback)
        rospy.Subscriber('/arm_controller/follow_joint_trajectory/status', GoalStatusArray, self.status_callback)
        rospy.spin()

    def goal_callback(self, msg):
        log_message = "Trajektoria przesłana o czasie: %s\n" % msg.header.stamp
        rospy.loginfo(log_message.strip())
        self.write_to_log(log_message)

    def status_callback(self, msg):
        if msg.status_list:
            latest_status = msg.status_list[-1]
            status_code = latest_status.status
            if status_code == 1:  # ACTIVE
                log_message = "Wykonanie trajektorii rozpoczęte o czasie: %s\n" % rospy.get_time()
                rospy.loginfo(log_message.strip())
                self.write_to_log(log_message)
            elif status_code == 3:  # SUCCEEDED
                log_message = "Trajektoria zakończona pomyślnie o czasie: %s\n" % rospy.get_time()
                rospy.loginfo(log_message.strip())
                self.write_to_log(log_message)
            elif status_code in [4, 5, 8]:  # ABORTED, REJECTED, CANCELLED
                log_message = "Wykonanie trajektorii zakończone niepowodzeniem (status %d) o czasie: %s\n" % (status_code, rospy.get_time())
                rospy.logwarn(log_message.strip())
                self.write_to_log(log_message)

    def write_to_log(self, message):
        self.log_file.write(message)
        self.log_file.flush()  # Upewnij się, że dane są zapisywane na dysku

    def shutdown_hook(self):
        self.log_file.close()
        rospy.loginfo("Trajectory Monitor node shutting down. Log file closed.")

if __name__ == '__main__':
    try:
        TrajectoryMonitor()
    except rospy.ROSInterruptException:
        pass

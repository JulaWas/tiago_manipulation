import rospy
from moveit_msgs.msg import DisplayTrajectory
from sensor_msgs.msg import JointState
from gazebo_msgs.msg import ModelStates
import csv
from datetime import datetime

counter = 0

# Inicjalizacja plików CSV
planned_csv_file = open("planned_trajectory_data.csv", mode="w", newline="")
planned_csv_writer = csv.writer(planned_csv_file)

actual_csv_file = open("tiago_trajectory_data.csv", mode="w", newline="")
actual_csv_writer = csv.writer(actual_csv_file)

ball_csv_file = open("ball_state_data.csv", mode="w", newline="")
ball_csv_writer = csv.writer(ball_csv_file)

# Flagi do sprawdzenia, czy nagłówki zostały już zapisane
planned_header_written = False
actual_header_written = False
ball_header_written = False

# Funkcja do zapisywania trajektorii planowanej
def trajectory_callback(msg):
    global planned_header_written, full_trajectory_header_written, counter

    counter = counter + 1

    for trajectory in msg.trajectory:
        joint_names = trajectory.joint_trajectory.joint_names

        # Tworzymy nagłówek dla trajektorii planowanej, jeśli jeszcze nie istnieje
        if not planned_header_written:
            header = ["Trajectory", "Time", "Time from Start"]
            for joint in joint_names:
                header.append(f"Planned Position - {joint}")
            for joint in joint_names:
                header.append(f"Planned Velocity - {joint}")
            for joint in joint_names:
                header.append(f"Planned Acceleration - {joint}")

            planned_csv_writer.writerow(header)
            planned_header_written = True

        # Zapisujemy dane planowanej trajektorii
        for point in trajectory.joint_trajectory.points:
            # Aktualny czas zapisu
            timestamp = datetime.now().isoformat(timespec='microseconds')
            # Tworzymy wiersz dla podstawowych danych planowanej trajektorii
            row = [counter, timestamp, point.time_from_start.to_sec()]
            row.extend(point.positions)
            row.extend(point.velocities if point.velocities else [None] * len(joint_names))
            row.extend(point.accelerations if point.accelerations else [None] * len(joint_names))
            planned_csv_writer.writerow(row)

# Funkcja do zapisywania rzeczywistych parametrów stawów robota
def joint_state_callback(msg):
    global actual_header_written

    joint_names = msg.name
    positions = msg.position
    velocities = msg.velocity if msg.velocity else [None] * len(joint_names)
    efforts = msg.effort if msg.effort else [None] * len(joint_names)

    # Tworzymy nagłówek dla rzeczywistych danych, jeśli jeszcze nie istnieje
    if not actual_header_written:
        header = ["Time"]
        for joint in joint_names:
            header.append(f"Actual Position - {joint}")
        for joint in joint_names:
            header.append(f"Actual Velocity - {joint}")
        for joint in joint_names:
            header.append(f"Actual Effort - {joint}")
        
        actual_csv_writer.writerow(header)
        actual_header_written = True

    # Zapisujemy rzeczywiste dane
    row = [datetime.now().isoformat(timespec='microseconds')]
    row.extend(positions)
    row.extend(velocities)
    row.extend(efforts)
    
    actual_csv_writer.writerow(row)

# Funkcja do zapisywania stanu modelu 'ball' z Gazebo
def ball_state_callback(msg):
    global ball_header_written

    # Sprawdzenie, czy model 'ball' znajduje się na liście modeli Gazebo
    if 'ball' in msg.name:
        ball_index = msg.name.index('ball')
        position = msg.pose[ball_index].position
        velocity = msg.twist[ball_index].linear

        # Tworzymy nagłówek, jeśli jeszcze nie istnieje
        if not ball_header_written:
            header = ["Time", "ball_x", "ball_y", "ball_z",
                      "ball_vx", "ball_vy", "ball_vz"]
            ball_csv_writer.writerow(header)
            ball_header_written = True

        # Zapisujemy pozycję i prędkość
        row = [
            datetime.now().isoformat(timespec='microseconds'),
            position.x, position.y, position.z,
            velocity.x, velocity.y, velocity.z
        ]
        ball_csv_writer.writerow(row)

def main():
    rospy.init_node('trajectory_plotter', anonymous=True)

    rospy.Subscriber("/move_group/display_planned_path", DisplayTrajectory, trajectory_callback)

    rospy.Subscriber("/joint_states", JointState, joint_state_callback)

    rospy.Subscriber("/gazebo/model_states", ModelStates, ball_state_callback)

    rospy.spin()

if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        # Zamknięcie plików po zakończeniu działania programu
        planned_csv_file.close()
        actual_csv_file.close()
        ball_csv_file.close()

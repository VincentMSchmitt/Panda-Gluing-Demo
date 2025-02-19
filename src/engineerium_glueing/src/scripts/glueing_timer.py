import rospy

class GlueingTimer:
    def __init__(self):
        self.timer_triggered = False
        self.timer_duration = rospy.get_param("glueing/wait_time", None)
        self.start_time = None
        self.timer = None

    def start_timer(self):
        """ Start the timer. """
        if self.timer_duration is None:
            raise ValueError("Timer: Timer duration is not found on the ROS-Param Server.")

        self.start_time = rospy.get_time()
        rospy.loginfo(f"Timer: Timer started. It will wait for {self.timer_duration} seconds.")
        self.timer = rospy.Timer(rospy.Duration(1), self._check_timer)  # Check every second

    def _check_timer(self, event):
        """ Check if the timer duration has passed """
        elapsed_time = rospy.get_time() - self.start_time
        if elapsed_time >= self.timer_duration:
            rospy.loginfo(f"Timer: Timer of {self.timer_duration} seconds finished.")
            self.timer.shutdown()  # Stop the timer
            self.timer_triggered = True

    def wait_for_timer(self):
        """ Wait for the timer to complete before proceeding """
        if not self.timer_triggered:
            rospy.loginfo("Timer: Waiting for the timer to complete...")
            while not self.timer_triggered:
                rospy.sleep(0.5)  # Wait for the timer to complete (half-second sleep)
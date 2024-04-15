import datetime
import cv2
import rospy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

# ROS callback function to handle incoming images
def image_callback(msg):
    
    global record, video
    # Convert ROS Image message to OpenCV format
    frame = bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")

    # Display the frame
    cv2.imshow("VideoFrame", frame)

    # Current date and time
    now = datetime.datetime.now().strftime("%d_%H-%M-%S")

    # Check for user keyboard input
    key = cv2.waitKey(33)

    if key == ord('q'):  # Press 'q' to exit
        rospy.signal_shutdown("User exit")
    
    elif key == ord('r'):  # Press 'r' to start recording
        print("Recording started")
        record = True
        video = cv2.VideoWriter("Video/" + str(now) + ".avi", fourcc, 20.0, (frame.shape[1], frame.shape[0]))
    
    elif key == ord('s'):  # Press 'w' to stop recording
        print("Recording stopped")
        record = False
        if video.isOpened():
            video.release()
    else:
        pass

    # Record frames if the 'record' flag is True
    if record:
        video.write(frame)

# Initialize ROS node
rospy.init_node('video_recorder', anonymous=True)

# Create a CvBridge to convert ROS Image messages to OpenCV format
bridge = CvBridge()

# ROS subscriber to receive images from a specified topic
image_topic = "/image_jpeg/compressed"  # Replace with your actual ROS image topic
rospy.Subscriber(image_topic, Image, image_callback)

# OpenCV video codec
fourcc = cv2.VideoWriter_fourcc(*'XVID')

# Initialize recording state
record = False
video = None

try:
    rospy.spin()
except KeyboardInterrupt:
    print("Shutting down")

# Release resources
if video is not None:
    video.release()
cv2.destroyAllWindows()



#!/usr/bin/env python3
'''
    Script for Camera Perception in ROS2 by using OpenCV
   
    See:
        - https://docs.ros.org/en/humble/Tutorials/Beginner-Client-Libraries/Writing-A-Simple-Py-Publisher-And-Subscriber.html
        - https://wiki.hiwonder.com/projects/JetArm/en/jetarm-orin-nano/docs/13.ROS2_OpenCV_Vision_Course.html

    Used AI for:
        - Adapting the OpenCV tutorial for use in the Gazebo simulation
        - Better understanding how to calibrate HSV color thresholds for object/image detection
        - Help resolve conflicts related to the correct identification of elements, in particular to distinguish correctly between the 'bowl' and the 'arm' in the detection
        - General support for coding and debugging
        
    Format of image frame chosen: HSV -> 'H'= hue [0-179], 'S'= saturation [0-255], 'V'= value [0-255]
    
    Workflow:
        1) Perception node is initialized -> create the bridge between OpenCV and Tiago (+ all the necessary structure)
        2) Camera of Tiago send an image frame to the Perception node -> that image is stored in the queue, waiting to be processed
        3) Perception node, when receive an image frame, lauch a callback function that convert the image in BGR format
        4) BGR frame is passed to a parallel thread, that process it to show a video
        5) Processing thread converts the image frame in HSV format, to isolate the colors well:
            - coke_can: H=[0,1], S=[45,255], V=[30,120] and H=[170,180], S=[45,255], V=[30,255]
            - beer:     H=[100,135], S=[120,255], V=[25,255]
            - bowl:     H=[0,180], S=[0,45], V=[200,255] 
                        NOTE: filtered by shape solidity/aspect ratio and wooden table context: H=[12,28], S=[50,255], V=[40,255]
        6) For each object to detect, we create three different binary "mask", according to that specific color selected
        7) Filter the noise and "clear"/"solve" the images from color issues
        8) Publish the result images to the topic, so that the rest of the environment can elaborate it

'''

# Libraries to use OpenCV
from __future__ import print_function 
import sys
import cv2
from sensor_msgs.msg import Image
from cv_bridge import CvBridge, CvBridgeError
import numpy as np
import signal
import queue
import threading
from sensor_msgs.msg import JointState

# ROS 2 Python APIs provide the topic subscription and prediction service
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


# Class that represent the python node for the Publisher
class CameraSensorPublisherNode(Node):

    # Constructor
    def __init__(self, name='camera_sensor_node_publisher'):
        super().__init__(name)
        
        # Initialize the parameter of the Camera node
        self.name= name
        self.image= None
        self.running= True
        self.image_sub= None
        
        # Create the queue (size=2) to store received images
        self.image_queue= queue.Queue(maxsize=2)
        
        # Create a CvBridge object to convert ROS Image to OpenCV format
        self.bridge = CvBridge()
        
        # Register "Ctrl+C" interrupt signal handler
        signal.signal(signal.SIGINT, self.shutdown)
        
        # Define the subscribtion to evaluate if Tiago's arm (='white') is moving or not
        self.arm_at_rest= True 
        self.create_subscription(JointState, '/joint_states', self.joint_callback, 10) 
        self.last_seen= {}
        
        # Initialize the publisher on the topic 'camera_sensor' and the publisher for the name of the objects detected
        self.publisher_images = self.create_publisher(Image, 'camera_sensor_analyzed', 10)
        self.publisher_detected = self.create_publisher(String, '/perception/detected_objects', 10)
        
        # Initialize the subscriber of the effective camera of Tiago to analyze what it sees (Image subscriber)
        self.subscription= self.create_subscription(Image, '/head_front_camera/rgb/image_raw', self.image_callback,10)
        
        # Creates a background thread for the image processing
        # => it calls image_processing() -> retrieving images from the queue and displaying them
        threading.Thread(target=self.image_processing, daemon=True).start()

    
    '''
        Callback function invoked when Tiago sends the images detected from it
        Process ROS Image messages and convert to OpenCV format
    '''
    def image_callback(self, ros_image):
        try:
            # Convert ROS Image message to OpenCV image
            self.image = self.bridge.imgmsg_to_cv2(ros_image, "bgr8")

            # If the queue is full, discard the oldest image
            if self.image_queue.full():
                self.image_queue.get()
        
            # Put the image into the queue to show it
            self.image_queue.put(self.image)

            # HERE: thread in parallel process the image and show it (image_processing())
            
        except Exception as e:
            self.get_logger().error(f"Error converting image: {e}")
       
        
    '''
        Callback function invoked when Tiago's arm state changes
        Used to understand if Tiago is pointing an object (=> camera occlusion) or NOT
        
        If arm's joint 2 is in rest position => set flag variable arm_at_rest=true, else => set arm_at_rest=false
    '''
    def joint_callback(self, arm_state_msg):
        
        # Check if 'arm_2_joint' is about -1.34 at rest and >0 when the arm is raised/pointing
        if 'arm_2_joint' in arm_state_msg.name:
            self.arm_at_rest= arm_state_msg.position[arm_state_msg.name.index('arm_2_joint')] < -1.0

        
    '''
        Retrive images from the queue and displaying them
        Loop through all the images detected and show them in the screen
        
        Debug: When the mouse points to the image, "color" it by using HSV format
        NOTE: Queue size=2 => when it's full, the oldest image is discarded
        
        Steps:
            1) Define the thresholds of HSV, calibrate by empirical experiment using Gazebo
            2) Iterate through each images collected
            3) Extract from the frame the HSV parameters
            4) Isolate the colors by creating a black-and-white mask
            5) Take the largest "silhouette" in the frame after the mask
            6) Register and draw the result obtained (shape of the silhouette)
            7) Publish on the related topic the objects detected and the images registered
            
    '''
    def image_processing(self):
        
        # DEBUG: Capture the pointing of the mouse when it goes on the image
        cv2.namedWindow('image')
        
        # Convert the image frame in HSV format
        cv2.setMouseCallback('image', self.mouse_callback)
        
        # ---- Step 1) Define the thresholds of HSV, calibrate by empirical experiment using Gazebo
        targets = {
            'coke_can': ([(np.array([0, 45, 30]),   np.array([1, 255, 120])),(np.array([170, 45, 30]), np.array([180, 255, 255]))], (0, 0, 255)),
            'beer':     ([(np.array([100, 120, 25]), np.array([135, 255, 255]))], (255, 100, 0)),
            'bowl':     ([(np.array([0, 0, 200]), np.array([180, 45, 255]))], (0, 255, 0)),
        }
    
        # Define the kernel and min area for image processing of coke and beer (easy cases)
        kernel_open= np.ones((3, 3), np.uint8)
        kernel_close= np.ones((15, 15), np.uint8)
        min_area= 25 #[px]
        
        # Define the kernel and specific params for image processing of bowl (challenging case)
        kernel_close_bowl= np.ones((5, 5), np.uint8)
        min_area_bowl= 12
        table_lower, table_upper = np.array([12, 50, 40]), np.array([28, 255, 255])  #coffee table color calibrate with mouse-click event

        
        # ---- Step 2) Iterate through each images collected ----
        while self.running:
            
            # Extract the image from the queue (+ Safety-check)
            frame= self.image_queue.get()
            if not self.running or frame is None: continue
            
            # ---- Step 3) Extract form the frame the HSV parameters ----
            hsv= cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
            
            # ---- Step 4) Isolate the color by creating the black-and-white mask ----
            
            # For each target object, get its HSV parameter defined 
            detected= []
            for label, (ranges, color) in targets.items():
                
                # Preliminary test: label detected='bowl' but arm is moving => Camera has confused 'arm' with the 'bowl'
                if label=='bowl' and not self.arm_at_rest: continue
                
                # Initalize the mask to use
                mask= np.zeros(hsv.shape[:2], dtype=np.uint8)
                
                # For each couple of lower-upper limits of the objects
                for lower, upper in ranges:
                    mask = cv2.bitwise_or(mask, cv2.inRange(hsv, lower, upper))
                
                # Isolate colors => create a black-and-white mask: 
                # - white= pixels of the frame that are in the HSV range of the object
                # - black= pixels of the frame that are out the HSV range of the object
                mask= cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel_open) # clear the mask from "light noise points"
                mask= cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel_close_bowl if label == 'bowl' else kernel_close) # clear the mask from "dark noise points"

                # Detect the the borders of the object after appling the mask (+Safety check)
                contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                if not contours: continue

                # ---- 5) Take the largest silhouette in the processed frame ----
                
                # Before taking the largest, filter each contour
                # => don't confuse between the arm of Tiago and the bowl (same color)
                frame_h, frame_w= frame.shape[:2]
                
                # Compute the countour for the 'bowl' => particular case since it has the same color of Tiago's arm
                if label=='bowl':
                    
                    # DEBUG
                    # cv2.imshow('bowl_mask', mask)
                    
                    valid_contours= []
                    
                    # For each 'white' countour detected (can be the differt part of Tiago's arm)
                    for contour in contours:
                        
                        # Compute the specific area of this countour
                        area= cv2.contourArea(contour)
                        
                        # Check if is effectively the bowl or a part of Tiago's arm, based on the area computed before
                        if area<min_area_bowl or area>4500:  continue
                        
                        # Compute the coordinates of the bowl's contour
                        cx, cy, cw, ch= cv2.boundingRect(contour)
                        
                        # Define a variable to collect the reason about why discard the following object detected
                        reason= None #None = no reason => 'bowl'
                        
                        # Preliminary checks => if we don't have a 'table backgound' => arm  => DISCARD
                        if (cx<=10) or (cx+cw >= frame_w-10) or (cy+ch >= frame_h-10):
                            reason = "edge"
                        elif (cy+ch) > int(frame_h*0.93):
                            reason = "too_low"
                        else:
                            
                            # Compute a more precise shape of the bowl (convex hull)
                            hull_area= cv2.contourArea(cv2.convexHull(contour))
                            
                            # Compute the solidity = rate between truth area and convex hull area [0,1]
                            solidity= area/hull_area if hull_area>0 else 0
                            
                            # Compute the ratio width-height of the rectangle (=contour) = proportion of the border detected
                            aspect_rate= cw / float(ch)
                            
                            # Define the correct context -> the bowl sits on the wooden table => wood in the ring around it
                                                    
                            # Compute padding and margin's coordinates of the environment around the object detected
                            # => evaluate if it's a coffee table
                            padding= max(6, int(0.6*max(cw, ch)))
                            x0, y0= max(0, cx-padding), max(0, cy-padding)
                            x1, y1= min(frame_w, cx+cw+padding), min(frame_h, cy+ch+padding)
                            
                            # Define the shape of the "potential" coffee table => 'cut out' the contour of the table
                            wood_color= cv2.inRange(hsv[y0:y1, x0:x1], table_lower, table_upper)
                            wood_color[(cy-y0):(cy-y0+ch), (cx-x0):(cx-x0+cw)] = 0
                            
                            # Compute the number of pixels that composed the external ring of the bowl detected
                            num_ring_pixels= (x1-x0)*(y1-y0) - cw*ch
                            
                            # Compute the % of pixels with wood color detected outo the ring of the bowl
                            wood_ratio= cv2.countNonZero(wood_color)/num_ring_pixels if num_ring_pixels > 0 else 0
                            
                            # Final check to detect if there's a bowl on the coffee table or the arm was wrongly detected
                            if solidity < 0.75 or not (0.4<aspect_rate<8.0):
                                reason= f"shape solid={solidity:.2f} aspect={aspect_rate:.2f}"
                            elif wood_ratio<0.15:
                                reason= f"wood={wood_ratio:.2f}"

                        # self.get_logger().info(f"bowl cand area={area:.0f} at ({cx},{cy}) -> {reason or 'OK'} wood={wood_ratio if reason is None or 'wood' in (reason or '') else -1:.2f}", throttle_duration_sec=1.0)
                        
                        if reason is None:
                            # HERE: effectively a bowl
                            valid_contours.append(contour)

                    if not valid_contours:  continue
                    largest_silhouette = max(valid_contours, key=cv2.contourArea)
                else:
                    # Exclude huge contourns for coke and beer
                    valid_contours= [c for c in contours if min_area<=cv2.contourArea(c)<=4000]
                    if not valid_contours: continue
                    
                    largest_silhouette = max(valid_contours, key=cv2.contourArea)
                            
                # Compute the area of this selected silhouette (+ Safety-check)
                area_silhouette= cv2.contourArea(largest_silhouette)
                if area_silhouette >= (min_area_bowl if label=='bowl' else min_area):
                    
                    # ---- 6) Register and draw the result obtained (shape of the silhouette) ----
                    
                    # Compute the coordinates of the border-rectangle of the largest shape selected
                    x, y, w, h= cv2.boundingRect(largest_silhouette)
                    
                    # If 'beer' => only the blue is detected =only 1/3 of the total shape
                    # => Add "artificially" the rest of the shape 
                    if label=='beer':
                        new_y= max(0, y - int(2.2 * h)) #=2/3 in height
                        h= (y+h)-new_y
                        y= new_y
                    
                    detected.append(label)
                    
                    # Draw in the screen the rectangle, name and coordinates of the "silhouette"'s area
                    cv2.rectangle(frame, (x, y), (x + w, y + h), color, 2)
                    cv2.putText(frame, f"{label} ({int(area_silhouette)}px)", (x, max(y - 8, 15)),cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)

            # Keep an object "detected" for 1s after the last sighting (short occlusions, eg: by the arm)
            now= self.get_clock().now().nanoseconds/1e9
            for lbl in detected:
                self.last_seen[lbl]= now
                
            for lbl, t in self.last_seen.items():
                if lbl not in detected and now-t<1.0:
                        detected.append(lbl)
            
            # ---- Step 7) Publish on the related topic the objects detected and the images registered ----
            
            # Publish the list of the name of the objects seen (separated by ',')
            list_objects_seen= String()
            list_objects_seen.data= ",".join(detected)
            self.publisher_detected.publish(list_objects_seen)

            # Convert from OpenCV format to a ROS messages => convert the "annoted" images
            out_image= self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
            
            # Publish the "annoted" images on ROS2 topic => image can be shown a video by different tools (RViz, another Image display, ...)
            self.publisher_images.publish(out_image)

            # Display image a video
            cv2.imshow('image', frame)
            cv2.waitKey(1)
    
    
    # Method that capture when the mouse is on the image shown window => convert all in HSV format
    def mouse_callback(self, event, x, y, flags, param):
        if event==cv2.EVENT_LBUTTONDOWN and self.image is not None:
            
            # Convert the image frame in HSV format
            hsv= cv2.cvtColor(self.image, cv2.COLOR_BGR2HSV)
            
            # Collect and print to log console the HSV parameter values
            h, s, v= hsv[y, x]
            print(f"Pixel ({x},{y}) -> H={h}, S={s}, V={v}")
    

    # Method called when "Ctrl-C" button is pressed to shutdown the entire systems
    def shutdown(self, signum, frame):
        self.get_logger().info("Shutting down...")
        self.running= False
        rclpy.shutdown()
    

# Main: Launch and run the perception node in parallel with the entire system (new terminal)
# Run in parallel a node that acts as a publisher of the camera perception detected by Tiago
def main(args=None):
    
    # Initialize the node
    rclpy.init(args=args)
    perception_node= CameraSensorPublisherNode()

    # Launch and run the node
    rclpy.spin(perception_node)

    # Destroy the node explicitly (optional, otherwise it will be done automatically when the garbage collector destroys the node object)
    perception_node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
import cv2
import numpy as np
import serial
import time
from ObjecttoGripForceLookup import class_to_gripforce

# NOTES:
# - Frame rate is slow
# - Consider implementing handshake to the serial monitor writing and reading
# - When reading and printing from the arduino, the system becomes exceedingly slow

weights_path = 'C:/Users/S00753015/Documents/Arduino/libraries/HEROGlove_Arduino_Library/examples/Computer_Vision/yolov3.weights'
config_path = 'C:/Users/S00753015/Documents/Arduino/libraries/HEROGlove_Arduino_Library/examples/Computer_Vision/yolov3.cfg'
coco_path = 'C:/Users/S00753015/Documents/Arduino/libraries/HEROGlove_Arduino_Library/examples/Computer_Vision/coco.names'
# Serial communication with Arduino
start_time = time.time()  # Get start time of program

comm_ser = serial.Serial('COM5', 115200)  # Replace 'COM5' with your Arduino port

# Load YOLO
net = cv2.dnn.readNet(weights_path, config_path)
layer_names = net.getLayerNames()

out_layers = net.getUnconnectedOutLayers()
print(f"out_layers: {out_layers}")

# Adjust indexing based on the actual output structure
if len(out_layers) > 0 and isinstance(out_layers[0], (np.ndarray, list)):
    output_layers = [layer_names[i[0] - 1] for i in out_layers]
else:
    output_layers = [layer_names[i - 1] for i in out_layers]

print(f"output_layers: {output_layers}")

classes = open(coco_path).read().strip().split("\n") # Load in the classes

# Initialize camera
cap = cv2.VideoCapture(1)

frame_skip = 10  # Number of frames to skip
frame_count = 0
last_class_sent = "" # Keep track of previous class detected

setup_time = time.time()                      # Time it takes to set up
print(f"setup time: {setup_time-start_time}") # Print

while True:
    loopstart_time = time.time() # Time the loop starts

    ret, frame = cap.read()
    frame_count += 1

    if frame_count % frame_skip != 0:
        continue
    height, width, channels = frame.shape

    # Prepare the frame for object detection
    blob = cv2.dnn.blobFromImage(frame, 0.00392, (128, 128), (0, 0, 0), True, crop=False)
    net.setInput(blob)
    outs = net.forward(output_layers)

    # Process the detections
    class_ids = []
    confidences = []
    boxes = []
    detected_class = None # Store current detected object

    for out in outs:
        for detection in out:
            scores = detection[5:]
            class_id = np.argmax(scores)
            confidence = scores[class_id]
            if confidence > 0.5:
                center_x = int(detection[0] * width)
                center_y = int(detection[1] * height)
                w = int(detection[2] * width)
                h = int(detection[3] * height)
                x = int(center_x - w / 2)
                y = int(center_y - h / 2)
                boxes.append([x, y, w, h])
                confidences.append(float(confidence))
                class_ids.append(class_id)

    indexes = cv2.dnn.NMSBoxes(boxes, confidences, 0.5, 0.4)
    detected_classes = set() 
    for i in range(len(boxes)):
        if i in indexes:
            x, y, w, h = boxes[i]
            label = str(classes[class_ids[i]])
            detected_classes.add(label)
            cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 0), 2)
            cv2.putText(frame, label, (x, y + 30), cv2.FONT_HERSHEY_PLAIN, 3, (0, 255, 0), 3)

    for detected_class in detected_classes:
        if detected_class != last_class_sent:
            if label in class_to_gripforce:
                desiredgripforce = class_to_gripforce[label]
            else:
                desiredgripforce = 0
            
            comm_ser.write((f'{desiredgripforce}\n').encode()) # Send class to arduino
            last_class_sent =  detected_class             # Update the previous detected class
            time.sleep(0.2)

    cv2.imshow("Image", frame)

    # arduino_message = ser.readline() # Read the messages printed by the arduino
    loopend_time = time.time()                         # Loop end time
    
    print(f"Loop time: {loopend_time-loopstart_time}") # print time of loop
    # print("Sent message: ", desiredgripforce)
    # print("Recieved message: ", arduino_message)

    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

cap.release()
comm_ser.close()
cv2.destroyAllWindows()

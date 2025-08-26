# Used to collect synchronized data for calibrating the FSR sensor
# The CSV generated file holds the data for you to put into excel file to compile all the columns and rows into a single file

import serial
import time
import threading
import tkinter as tk
from tkinter import filedialog
import queue
import csv
from gdx import gdx

desired_name = filedialog.asksaveasfilename(title="Save CSV file as..", defaultextension=".csv", filetypes=[("CSV Files", "*.csv")])
samplerate = 10  # 'This sample rate must be as close to the Arduino sample rate as possible for the data to be comparable

# Arduino Reader Thread
def read_arduino(port, baudrate, logger_queue, plotter_queue, stop_flag):
    ser = serial.Serial(port, baudrate)
    while not stop_flag.is_set():
        if ser.in_waiting:
            line = ser.readline().decode().strip()
            timestamp = time.time()
            logger_queue.put(('arduino', timestamp, line))
            plotter_queue.put(('arduino', timestamp, line))
    ser.close()

# Dynamometer Reader Thread
def read_dynamometer(logger_queue, plotter_queue, stop_flag):
    g = gdx.gdx()
    g.open(connection='usb') 
    g.select_sensors([1])    # Number in brackets is to select the large force sensor on the dynamometer
    g.start(samplerate)            

    while not stop_flag.is_set():
        data = g.read()
        if data is None:
            break
        timestamp = time.time()
        logger_queue.put(('dynamometer', timestamp, data[0]))
        plotter_queue.put(('dynamometer', timestamp, data[0]))
    g.stop()
    g.close()

# Logger Thread
def log_data(logger_queue, stop_flag, merge_window=0.05):
    import bisect
    arduino_data = []
    dynamo_data = []

    with open(desired_name, mode='w', newline='') as file:
        writer = csv.writer(file)
        writer.writerow(['timestamp', 'arduino_value', 'dynamometer_value'])

        while not stop_flag.is_set() or not logger_queue.empty():
            try:
                source, timestamp, value = logger_queue.get(timeout=0.5)
                if source == 'arduino':
                    arduino_data.append((timestamp, value))
                elif source == 'dynamometer':
                    dynamo_data.append((timestamp, value))

                # Try to align the closest pair within merge_window
                while arduino_data and dynamo_data:
                    t_arduino, v_arduino = arduino_data[0]
                    t_dynamo, v_dynamo = dynamo_data[0]
                    if abs(t_arduino - t_dynamo) <= merge_window:
                        avg_time = (t_arduino + t_dynamo) / 2
                        writer.writerow([avg_time, v_arduino, v_dynamo])
                        arduino_data.pop(0)
                        dynamo_data.pop(0)
                    elif t_arduino < t_dynamo:
                        writer.writerow([t_arduino, v_arduino, ''])
                        arduino_data.pop(0)
                    else:
                        writer.writerow([t_dynamo, '', v_dynamo])
                        dynamo_data.pop(0)

            except queue.Empty:
                continue

        # Flush remaining entries
        for t, v in arduino_data:
            writer.writerow([t, v, ''])
        for t, v in dynamo_data:
            writer.writerow([t, '', v])

def start_ReadandWrite(logger_queue, plotter_queue):
    stop_flag = threading.Event()
    threads = []

    arduino_thread = threading.Thread(target=read_arduino, args=('COM3', 115200, logger_queue, plotter_queue, stop_flag))
    arduino_thread.start()
    threads.append(arduino_thread)

    # dynamometer_thread = threading.Thread(target=read_dynamometer, args=(logger_queue, plotter_queue, stop_flag))
    # dynamometer_thread.start()
    # threads.append(dynamometer_thread)

    logger_thread = threading.Thread(target=log_data, args=(logger_queue, stop_flag))
    logger_thread.start()
    threads.append(logger_thread)
    
    return stop_flag, threads

    # try:
    #     input("Press Enter to stop...\n")
    # finally:
    #     stop_flag.set()
    #     arduino_thread.join()
    #     #dynamo_thread.join()
    #     logger_thread.join()
    #     print("Data collection complete.")

# if __name__ == "__main__":
#     main()
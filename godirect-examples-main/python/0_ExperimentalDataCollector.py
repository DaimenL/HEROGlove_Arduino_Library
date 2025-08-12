# Used to collect data from the HERO Glove
    # Also synchronizes data from up to 2 serial devices
    # Also provides live plotter for data

import serial
import time
import threading
import tkinter as tk
from tkinter import filedialog
import queue
import csv
from gdx import gdx
import matplotlib.pyplot as plt
import matplotlib.animation as animation

desired_name = filedialog.asksaveasfilename(title="Save CSV file as..", defaultextension=".csv", filetypes=[("CSV Files", "*.csv")])
samplerate = 10  # 'This sample rate must be as close to the Arduino sample rate as possible for the data to be comparable

# Arduino Reader Thread
def read_arduino(port, baudrate, data_queue, stop_flag):
    ser = serial.Serial(port, baudrate)
    while not stop_flag.is_set():
        if ser.in_waiting:
            line = ser.readline().decode().strip()
            timestamp = time.time()
            
            # Split the string from arduino by the commas and convert to float datatype
            try:
                values = [float(v) for v in line.split(',')]
            except ValueError:
                continue

            for idx, val in enumerate(values):
                data_queue.put((f'arduino_{idx}', timestamp, val))
    ser.close()

# Dynamometer Reader Thread
def read_dynamometer(data_queue, stop_flag):
    g = gdx.gdx()
    g.open(connection='usb') 
    g.select_sensors([1])    # Number in brackets is to select the large force sensor on the dynamometer
    g.start(samplerate)            

    while not stop_flag.is_set():
        data = g.read()
        if data is None:
            break
        timestamp = time.time()
        data_queue.put(('dynamometer', timestamp, data[0]))
    g.stop()
    g.close()

# Logger Thread
def log_data(data_queue, log_queue, stop_flag, merge_window=0.05):
    series_names = set()
    data_buffer = {}

    # arduino_data = []
    # dynamo_data = []

    with open(desired_name, mode='w', newline='') as file:
        writer = None
        #writer = csv.writer(file)
        #writer.writerow(['timestamp', 'arduino_value', 'dynamometer_value'])

        while not stop_flag.is_set() or not data_queue.empty():
            try:
                source, timestamp, value = data_queue.get(timeout=0.1)
                log_queue.put((source, timestamp, value))  # Pass to plotter

                if timestamp not in data_buffer:
                    data_buffer[timestamp] = {}
                data_buffer[timestamp][source] = value
                series_names.add(source)
                
                # Writer starts when we know all columns
                if writer is None and len(series_names) > 0:
                    header = ['timestamp'] + sorted(series_names)
                    writer = csv.DictWriter(file, fieldnames=header)
                    writer.writeheader()

                if writer:
                    row = {'timestamp': timestamp}
                    for name in series_names:
                        row[name] = data_buffer[timestamp].get(name, '')
                    writer.writerow(row)
                    file.flush
            except queue.Empty:
                continue

        #         if source == 'arduino':
        #             arduino_data.append((timestamp, value))
        #         elif source == 'dynamometer':
        #             dynamo_data.append((timestamp, value))

        #         while arduino_data and dynamo_data:
        #             t_arduino, v_arduino = arduino_data[0]
        #             t_dynamo, v_dynamo = dynamo_data[0]
        #             if abs(t_arduino - t_dynamo) <= merge_window:
        #                 avg_time = (t_arduino + t_dynamo) / 2
        #                 writer.writerow([avg_time, v_arduino, v_dynamo])
        #                 arduino_data.pop(0)
        #                 dynamo_data.pop(0)
        #             elif t_arduino < t_dynamo:
        #                 writer.writerow([t_arduino, v_arduino, ''])
        #                 arduino_data.pop(0)
        #             else:
        #                 writer.writerow([t_dynamo, '', v_dynamo])
        #                 dynamo_data.pop(0)

        #     except queue.Empty:
        #         continue

        # for t, v in arduino_data:
        #     writer.writerow([t, v, ''])
        # for t, v in dynamo_data:
        #     writer.writerow([t, '', v])

# Main
def main():
    data_queue = queue.Queue()
    log_queue = queue.Queue()
    stop_flag = threading.Event()

    arduino_thread = threading.Thread(target=read_arduino, args=('COM3', 115200, data_queue, stop_flag))
    # dynamo_thread = threading.Thread(target=read_dynamometer, args=(data_queue, stop_flag))
    logger_thread = threading.Thread(target=log_data, args=(data_queue, log_queue, stop_flag))

    arduino_thread.start()
    # dynamo_thread.start()
    logger_thread.start()

    # Begin required steps for creating the live figure
    plt.ion()
    fig,ax = plt.subplots()
    data_series = {} 

    try:
        while True:
            try:
                source, timestamp, value = log_queue.get(timeout=0.1)
                if source not in data_series:
                    line, = ax.plot([], [], label=source)
                    data_series[source] = {"x": [], "y": [], "line": line}
                    ax.legend()

                series = data_series[source]
                series["x"].append(timestamp)
                series["y"].append(value)
                series["x"] = series["x"][-100:]
                series["y"] = series["y"][-100:]

                series["line"].set_xdata(series["x"])
                series["line"].set_ydata(series["y"])

                ax.relim()
                ax.autoscale_view()

                plt.draw()
                plt.pause(0.01)

            except queue.Empty:
                pass

    except KeyboardInterrupt:
        pass
    finally:
        stop_flag.set()
        arduino_thread.join()
        # dynamo_thread.join()
        logger_thread.join()
        print("Data collection complete.")

if __name__ == "__main__":
    main()
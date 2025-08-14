import serial
import time
import threading
import tkinter as tk
from tkinter import filedialog
import queue
import csv

import pyqtgraph as pg
from PyQt5 import QtCore, QtWidgets

# The following colours are the Ontario Tech Official colours
colour1 = '#003C71' # Future Blue used for FSR reading
colour2 = '#0077CA' # Simcoe Blue used for setpoint
colour3 = '#E75D2A' # Tech Tangerine used for error
colour4 = '#ACA39A' # Warm Grey used for X
colour5 = '#A7A8AA' # Cool Grey used for X
colour6 = '#5B6770' # Dark Grey used for control move
colour7 = '#00283C' # Spirit Navy used for X

class MainWindow(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()

        self.plot_graph = pg.PlotWidget()
        self.setCentralWidget(self.plot_graph)

        # Customization options
        self.plot_graph.setBackground("w")                 # White background
        self.plot_graph.setTitle()                         # No title needed
        self.plot_graph.setLabel("left", 'Grip Force (N)') # Y axis
        self.plot_graph.setLabel("bottom", 'Time (S)')     # X axis
        self.plot_graph.setXRange(0, 300)                  # 0 to 5 mins max
        self.plot_graph.setYRange(-1, 16)                  # -1 to 16 Newtons max
        self.plot_graph.addLegend()                        # Add legend
        self.time = list(range(500))                       # 500 datapoints on the plot at 1 time
        fsr_pen = pg.mkPen(color=(colour1), width=5)
        setpoint_pen = pg.mkPen(color=(colour2), width=5)
        error_pen = pg.mkPen(color=(colour3), width=5) 
        controlmove_pen = pg.mkPen(color=(colour6), width=5)


        # Lines to plot
        self.plot_line("Grip Force (N)", time,  grip_force, fsr_pen)
        self.plot_line("Setpoint (N)", time, setpoint, setpoint_pen)

    def plot_line(self, name, time, Y, pen):
        self.plot_graph.plot(
            time=time,
            Y = Y,
            name=name,
            pen=pen,
        )
    
    def update_plot(self):
        self.time = self.time[1:]
        self.time.append(self.time[-1] + 1)
        self.temperature = self.temperature[1:]
        self.temperature.append(randint(20, 40))
        self.line.setData(self.time, self.temperature)


app = QtWidgets.QApplication([])
main = MainWindow()
main.show()
app.exec()

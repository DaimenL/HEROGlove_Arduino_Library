import queue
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
    def __init__(self, plotter_queue, Y_LABEL):
        super().__init__()
        self.plotter_queue = plotter_queue

        self.plot_widget = pg.PlotWidget()
        self.setCentralWidget(self.plot_widget)

        self.x_data, self.y1, self.y2 = [], [], []

        # Customization options
        self.plot_widget.setBackground("w")                 # White background
        self.plot_widget.setTitle()                         # No title needed
        self.plot_widget.setLabel("left", Y_LABEL) # Y axis
        self.plot_widget.setLabel("bottom", 'Time (S)')     # X axis
        self.plot_widget.setXRange(0, 500)                  # 500 datapoints at a time (about 500 seconds)
        self.plot_widget.setYRange(-1, 16)                  # -1 to 16 Newtons max
        self.plot_widget.addLegend()                        # Add legend
        self.time = list(range(500))                        # 500 datapoints on the plot at 1 time
        fsr_pen = pg.mkPen(color=(colour1), width=5)
        setpoint_pen = pg.mkPen(color=(colour2), width=5)
        # error_pen = pg.mkPen(color=(colour3), width=5) 
        # controlmove_pen = pg.mkPen(color=(colour6), width=5)
        
        # Lines to plot
        self.fsr_line = self.plot_widget.plot([], [], pen=fsr_pen, name="Grip Force")
        self.setpoint_line = self.plot_widget.plot([], [], pen=setpoint_pen, name="User Force")

        self.timer = QtCore.QTimer()
        self.timer.timeout.connect(self.update_plot)
        self.timer.start(10)  # update every 10 ms
    
    def update_plot(self):
        while not self.plotter_queue.empty():
            source, timestamp, data_str = self.plotter_queue.get()
            
            # Convert to numbers
            numbers = data_str.split(',')  # Split by commas
            try:
                y1_val = float(numbers[2])
                y2_val = float(numbers[4])
            except (ValueError, TypeError):
                y1_val = float('nan')
                y2_val = float('nan')

            self.x_data.append(len(self.x_data))
            self.y1.append(y1_val)
            self.y2.append(y2_val)

        self.fsr_line.setData(self.x_data[-500:], self.y1[-500:])
        self.setpoint_line.setData(self.x_data[-500:], self.y2[-500:])
        self.plot_widget.setXRange(max(0, len(self.x_data) - 500), len(self.x_data))
        

# if __name__ == "__main__":
#     app = QtWidgets.QApplication([])
#     data_queue = queue.Queue()
#     window = MainWindow(data_queue)
#     window.show()
#     app.exec()
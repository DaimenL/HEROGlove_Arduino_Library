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
    def __init__(self, data_queue):
        super().__init__()
        self.data_queue = data_queue

        self.plot_widget = pg.PlotWidget()
        self.setCentralWidget(self.plot_widget)

        self.x_data, self.y1, self.y2 = [], [], []

        # Customization options
        self.plot_widget.setBackground("w")                 # White background
        self.plot_widget.setTitle()                         # No title needed
        self.plot_widget.setLabel("left", 'Grip Force (N)') # Y axis
        self.plot_widget.setLabel("bottom", 'Time (S)')     # X axis
        self.plot_widget.setXRange(0, 300)                  # 0 to 5 mins max
        self.plot_widget.setYRange(-1, 16)                  # -1 to 16 Newtons max
        self.plot_widget.addLegend()                        # Add legend
        self.time = list(range(500))                       # 500 datapoints on the plot at 1 time
        fsr_pen = pg.mkPen(color=(colour1), width=5)
        setpoint_pen = pg.mkPen(color=(colour2), width=5)
        # error_pen = pg.mkPen(color=(colour3), width=5) 
        # controlmove_pen = pg.mkPen(color=(colour6), width=5)
        
        # Lines to plot
        self.fsr_line = self.plot_widget.plot([], [], pen=fsr_pen, name="Grip Force")
        self.setpoint_line = self.plot_widget.plot([], [], pen=setpoint_pen, name="Setpoint")

        self.timer = QtCore.QTimer()
        self.timer.timeout.connect(self.update_plot)
        self.timer.start(10)  # update every 10 ms
    
    def update_plot(self):
        while not self.data_queue.empty():
            numbers = self.data_queue.get()
            self.x_data.append(len(self.x_data))
            self.y1.append(numbers[0])
            self.y2.append(numbers[1])
        self.fsr_line.setData(self.x_data, self.y1)
        self.setpoint_line.setData(self.x_data, self.y2)

# if __name__ == "__main__":
#     app = QtWidgets.QApplication([])
#     data_queue = queue.Queue()
#     window = MainWindow(data_queue)
#     window.show()
#     app.exec()
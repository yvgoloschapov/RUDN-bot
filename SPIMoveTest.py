import spidev
import time
class RobotController:
    def __init__(self, bus=0, device=0):
        self.spi = spidev.SpiDev()
        self.spi.open(bus, device)
        self.spi.max_speed_hz = 500000
        self.spi.mode = 0
        print("SPI connected successfully")
    def move(self, dir_a, speed_a, dir_b, speed_b, duration):
        start_byte = 0xAF
        stop_byte = 0xFA
        duration_byte = int(min(duration * 10, 255))
        print(duration_byte)
        packet = [start_byte, dir_a, speed_a, dir_b, speed_b, duration_byte, stop_byte]
        print(packet)
        try:
            self.spi.xfer2(packet)
            print(f"Send: MotorA({dir_a}, {speed_a}); MotorB({dir_b}, {speed_b}); Duration = {duration}")
            time.sleep(duration + 0.1)
        except Exception as e:
            print(f"Error while send: {e}")
    def stop(self):
        self.move(0, 0, 0, 0, 0)
    def __del__(self):
        self.spi.close()
if __name__ == "__main__":
    robot = RobotController()
    robot.stop()
    while True:
        try:
            startSignal = int(input("Send 1 to move or 0 to do nothing: "))
            if startSignal:
                robot.move(1, 255, 0, 255, 0.7)
                robot.move(0, 200, 1, 200, 2)
            else:
                robot.stop()
        except KeyboardInterrupt:
            robot.stop()
            print("Programm stopped")

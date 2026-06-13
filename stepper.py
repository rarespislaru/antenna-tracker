import RPi.GPIO as GPIO
import serial
import time

# ---- Config ----
SERIAL_PORT = "/dev/ttyAMA3"
DRIVER_ADDR = 0x00
MICROSTEPS  = 1      # 1, 2, 4, 8, 16, 32, 64, 128, 256

START_DELAY = 0.002
MIN_DELAY   = 0.001
ACCEL_STEPS = 100

MRES_MAP = {256:0, 128:1, 64:2, 32:3, 16:4, 8:5, 4:6, 2:7, 1:8}


# ---- UART helpers ----
def crc8(data):
	crc = 0
	for b in data:
		for _ in range(8):
			crc = ((crc << 1) ^ 0x07) & 0xFF if (crc >> 7) ^ (b & 1) else (crc << 1) & 0xFF
			b >>= 1
	return crc

def uart_write(ser, reg, value):
	d = [0x05, DRIVER_ADDR, reg | 0x80,
		 (value >> 24) & 0xFF, (value >> 16) & 0xFF,
		 (value >> 8)  & 0xFF,  value & 0xFF]
	d.append(crc8(d))
	ser.write(bytes(d))
	ser.flush()
	time.sleep(0.01)

def configure_drivers():
	mres = MRES_MAP.get(MICROSTEPS, 5)
	ser = serial.Serial(SERIAL_PORT, 115200)
	try:
		# GCONF: mstep_reg_select=1, pdn_disable=1, I_scale_analog=0, en_spreadcycle=1
		uart_write(ser, 0x00, (1 << 7) | (1 << 6) | (1 << 2))
		# GLOBALSCALER = 0 (full scale current)
		uart_write(ser, 0x0B, 0)
		# IHOLD=31, IRUN=31 (max), IHOLDDELAY=15
		uart_write(ser, 0x10, 31 | (31 << 8) | (15 << 16))
		# CHOPCONF: toff=3, hstrt=5, tbl=2, vsense=0, MRES
		uart_write(ser, 0x6C, 0x00010053 | (mres << 24))
		print(f"Configured: {MICROSTEPS} microsteps, max current.")
	finally:
		ser.close()


# ---- Stepper interface ----
def stepper_init(step_pin, dir_pin, en_pin):
	GPIO.setmode(GPIO.BCM)
	GPIO.setwarnings(False)
	for pin in (step_pin, dir_pin, en_pin):
		GPIO.setup(pin, GPIO.OUT)
	GPIO.output(en_pin, GPIO.HIGH)
	GPIO.output(dir_pin, GPIO.LOW)
	GPIO.output(step_pin, GPIO.LOW)
	time.sleep(0.1)
	GPIO.output(en_pin, GPIO.LOW)
	time.sleep(0.2)
	return {"step": step_pin, "dir": dir_pin, "en": en_pin}

def move(motor, steps, direction):
	GPIO.output(motor["dir"], GPIO.HIGH if direction else GPIO.LOW)
	time.sleep(0.1)
	accel = min(ACCEL_STEPS, steps // 2)
	for i in range(steps):
		if accel and i < accel:
			d = START_DELAY - (START_DELAY - MIN_DELAY) * (i / accel)
		elif accel and i >= steps - accel:
			d = START_DELAY - (START_DELAY - MIN_DELAY) * ((steps - 1 - i) / accel)
		else:
			d = MIN_DELAY
		GPIO.output(motor["step"], GPIO.HIGH)
		time.sleep(d)
		GPIO.output(motor["step"], GPIO.LOW)
		time.sleep(d)


if __name__ == "__main__":
	configure_drivers()
	try:
		motor1 = stepper_init(21, 22, 23)
		motor2 = stepper_init(17, 18, 19)
		move(motor1, 3000, 1)
		move(motor2, 3000, 1)
		print("Done. Holding (Ctrl+C to release).")
		while True:
			time.sleep(1)
	except KeyboardInterrupt:
		pass
	finally:
		GPIO.output(23, GPIO.HIGH)
		GPIO.output(19, GPIO.HIGH)
		GPIO.cleanup()


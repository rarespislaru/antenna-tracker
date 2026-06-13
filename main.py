"""
Antenna tracker code
2Space - 2026 Project Octopus
"""
from stepper import *
from lora import *
from gps_logger import *

initial_lora_packets = 20
gps_fix_count = 5

def main():
	# Initialization
	gps_latitude = 0.0
	gps_longitude = 0.0

	motor1 = stepper_init(21, 22, 23)
	motor2 = stepper_init(17, 18, 19)

	cfg = ReceiverConfig(freq_mhz=429.4)
	rx = TARSReceiver(cfg)
	rx.start()

	# Get first GPS coords
	fix_count = 0
	logger = GpsLogger(uart="/dev/ttyAMA0", verbose=False, status_interval=0)

	def on_sentence(sentence):
		nonlocal fix_count, gps_latitude, gps_longitude
		if 'GGA' in sentence and logger.state.has_fix:
			fix_count += 1
			if fix_count >= gps_fix_count:
				gps_latitude = logger.state.latitude
				gps_longitude = logger.state.longitude
				logger.stop()

	logger.on_sentence = on_sentence
	logger.start()

	# Wait for LoRa packets
	for i, packet in enumerate(rx.receive()):
		print(packet.altitude_m, packet.latitude, packet.longitude)
		if i >= initial_lora_packets:
			break

	# After LoRa confirm
	# Kalman filter + stepper following antenna

if __name__ == "__main__":
	main()
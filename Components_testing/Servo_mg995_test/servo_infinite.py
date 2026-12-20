import time
from gpiozero import Servo

# Define the Raspberry Pi GPIO pins (change them to match your physical wiring)
PIN_MG995_1 = 17
PIN_MG995_2 = 18
PIN_SG90 = 27

# Initialize the servos with the standard pulse limits (0.5 ms to 2.5 ms)
# gpiozero accepts values from -1.0 (0 degrees) to 1.0 (180 degrees)
servo_mg1 = Servo(PIN_MG995_1, min_pulse_width=0.5/1000, max_pulse_width=2.5/1000)
servo_mg2 = Servo(PIN_MG995_2, min_pulse_width=0.5/1000, max_pulse_width=2.5/1000)
servo_sg90 = Servo(PIN_SG90, min_pulse_width=0.5/1000, max_pulse_width=2.5/1000)

print("=== Teste Contínuo de Servos Iniciado ===")
print("A mover os 3 servos continuamente. Pressiona Ctrl+C para parar.")

try:
    while True:
        # 1. Move gradually from -1.0 (0 degrees) to 1.0 (180 degrees)
        for i in range(-10, 11):
            val = i / 10.0
            servo_mg1.value = val
            servo_mg2.value = val
            servo_sg90.value = val
            time.sleep(0.04) # Adjust the speed by changing this duration
            
        # 2. Move gradually back from 1.0 (180 degrees) to -1.0 (0 degrees)
        for i in range(10, -11, -1):
            val = i / 10.0
            servo_mg1.value = val
            servo_mg2.value = val
            servo_sg90.value = val
            time.sleep(0.04)

except KeyboardInterrupt:
    print("\nTeste terminado pelo utilizador. A libertar os servos...")
    servo_mg1.detach()
    servo_mg2.detach()
    servo_sg90.detach()

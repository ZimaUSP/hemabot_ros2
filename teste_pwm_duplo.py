from gpiozero import PWMLED
from signal import pause

PINO_A = 18
PINO_B = 19
FREQ = 1000   # 1 kHz
DUTY_A = 0.5  # 50%
DUTY_B = 0.5  # 50%

pwm_a = PWMLED(PINO_A, frequency=FREQ)
pwm_b = PWMLED(PINO_B, frequency=FREQ)

pwm_a.value = DUTY_A
pwm_b.value = DUTY_B

print(f"PWM ativo: GPIO{PINO_A} a {DUTY_A*100:.0f}% e GPIO{PINO_B} a {DUTY_B*100:.0f}% ({FREQ} Hz). Ctrl+C para parar.")
pause()

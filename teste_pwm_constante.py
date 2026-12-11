from gpiozero import PWMLED
from signal import pause

pwm = PWMLED(18, frequency=1000)   # GPIO17, 1 kHz

pwm.value = 0.6                    # 50% de duty cycle

print("PWM de 50% ativo no GPIO17 (1 kHz). Ctrl+C para parar.")
pause()                            # mantém o programa rodando

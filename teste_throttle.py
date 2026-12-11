from rpi_hardware_pwm import HardwarePWM

# Canal 0 = GPIO 18 (pino físico 12) | 5000 Hz para o filtro RC alisar bem
pwm = HardwarePWM(pwm_channel=0, hz=5000, chip=0)
pwm.start(0)

print("Throttle no GPIO 18 (pino físico 12) | 5 kHz")
print("Digite um valor de 0 a 100 (ou 'q' para sair):")

try:
    while True:
        entrada = input("Duty (%) > ").strip().lower()
        if entrada in ("q", "sair"):
            break
        try:
            duty = float(entrada.replace(",", "."))
            if 0 <= duty <= 100:
                pwm.change_duty_cycle(duty)
                tensao = (duty / 100.0) * 3.3
                print(f"-> Duty: {duty:.1f}% (estimado no filtro RC: ~{tensao:.2f} V)")
            else:
                print("Digite um valor entre 0 e 100.")
        except ValueError:
            print("Valor inválido. Exemplo: 30")
except KeyboardInterrupt:
    pass
finally:
    pwm.change_duty_cycle(0)
    pwm.stop()
    print("\nPWM zerado e desligado.")

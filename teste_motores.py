from rpi_hardware_pwm import HardwarePWM
from gpiozero import OutputDevice

# ---- Configuração ----
FREQ = 1000    # frequência do PWM em Hz

# Pi 4 e anteriores: CHIP = 0, canais 0 (GPIO18) e 1 (GPIO19)
# Pi 5:              CHIP = 2, canais 2 (GPIO18) e 3 (GPIO19)
CHIP = 0
CANAL_M1 = 0
CANAL_M2 = 1

PIN_DIR_M1 = 5
PIN_DIR_M2 = 6
PIN_BRK_M1 = 17
PIN_BRK_M2 = 27
# ----------------------

# PWM por hardware
m1 = HardwarePWM(pwm_channel=CANAL_M1, hz=FREQ, chip=CHIP)
m2 = HardwarePWM(pwm_channel=CANAL_M2, hz=FREQ, chip=CHIP)
m1.start(0)
m2.start(0)

# Variáveis booleanas (todas iniciam em 0 / False)
direcao = {
    1: OutputDevice(PIN_DIR_M1, initial_value=False),
    2: OutputDevice(PIN_DIR_M2, initial_value=False),
}
freio = {
    1: OutputDevice(PIN_BRK_M1, initial_value=False),
    2: OutputDevice(PIN_BRK_M2, initial_value=False),
}
duty = {1: 0.0, 2: 0.0}
pwm = {1: m1, 2: m2}

AJUDA = """
Comandos:
  p <0-100>      duty cycle nos dois motores     ex: p 50
  p1 / p2 <0-100> duty cycle de um motor         ex: p1 30
  d1 / d2 [0|1]  direção do motor (sem valor = inverte)   ex: d1 1
  b1 / b2 [0|1]  freio do motor (sem valor = inverte)     ex: b2 1
  s              mostra o estado atual
  h              mostra esta ajuda
  q              sair
"""


def mostrar_estado():
    print(f"\n{'':8}{'Motor 1':>10}{'Motor 2':>10}")
    print(f"{'Duty %':8}{duty[1]:>10.1f}{duty[2]:>10.1f}")
    print(f"{'Direção':8}{int(direcao[1].value):>10}{int(direcao[2].value):>10}")
    print(f"{'Freio':8}{int(freio[1].value):>10}{int(freio[2].value):>10}\n")


def ler_bool(partes, atual):
    """Sem argumento inverte; com argumento 0/1 define."""
    if len(partes) < 2:
        return not atual
    if partes[1] in ("0", "1"):
        return partes[1] == "1"
    raise ValueError("use 0 ou 1")


def ler_duty(texto):
    v = float(texto.replace(",", "."))
    if not 0 <= v <= 100:
        raise ValueError("duty deve estar entre 0 e 100")
    return v


print(f"Teste de motores | PWM {FREQ} Hz")
print(AJUDA)
mostrar_estado()

try:
    while True:
        partes = input("> ").strip().lower().split()
        if not partes:
            continue
        cmd = partes[0]

        try:
            if cmd in ("q", "sair"):
                break

            elif cmd == "h":
                print(AJUDA)

            elif cmd == "s":
                mostrar_estado()

            elif cmd == "p":
                v = ler_duty(partes[1])
                for n in (1, 2):
                    duty[n] = v
                    pwm[n].change_duty_cycle(v)
                print(f"-> Duty dos dois motores: {v:.1f}%")

            elif cmd in ("p1", "p2"):
                n = int(cmd[1])
                v = ler_duty(partes[1])
                duty[n] = v
                pwm[n].change_duty_cycle(v)
                print(f"-> Motor {n}: duty {v:.1f}%")

            elif cmd in ("d1", "d2"):
                n = int(cmd[1])
                novo = ler_bool(partes, direcao[n].value)
                direcao[n].value = novo
                print(f"-> Motor {n}: direção = {int(novo)}")

            elif cmd in ("b1", "b2"):
                n = int(cmd[1])
                novo = ler_bool(partes, freio[n].value)
                freio[n].value = novo
                print(f"-> Motor {n}: freio = {int(novo)}")

            else:
                print("Comando desconhecido. Digite 'h' para ajuda.")

        except IndexError:
            print("Faltou o valor. Exemplo: p 50")
        except ValueError as e:
            print(f"Valor inválido: {e}")

except KeyboardInterrupt:
    pass
finally:
    # Estado seguro: PWM em 0, freio e direção em 0
    m1.change_duty_cycle(0)
    m2.change_duty_cycle(0)
    m1.stop()
    m2.stop()
    for d in (*direcao.values(), *freio.values()):
        d.off()
        d.close()
    print("\nMotores desligados.")

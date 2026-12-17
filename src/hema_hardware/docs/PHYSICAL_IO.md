# I/O fisica do Hema V4

## Mapeamento consolidado

| Joint ROS | Lado fisico | PWM/analogico | Reverse | L-Brake | Hall |
|---|---|---:|---:|---:|---:|
| `left_wheel_joint` | driver direito (RD) | BCM18 / canal 0 | BCM23 | BCM24 | BCM25 |
| `right_wheel_joint` | driver esquerdo (LD) | BCM13 / canal 1 | BCM16 | BCM20 | BCM21 |

A troca entre o nome do joint e o lado fisico decorre da rotacao de pi usada para normalizar o
CAD em REP-103. Ela coincide com a troca de rodas presente no `diff_drive_controller`.

O throttle usa PWM filtrado pela PCB. A documentacao registra alimentacao de 5 V, filtro de
2,2 kOhm/2,2 uF e inicio de movimento proximo de 1,3 V. Reverse e L-Brake passam por buffers
AHCT: Reverse em nivel baixo seleciona sentido horario e L-Brake em nivel baixo aciona o freio.
Cada Hall fornece 15 bordas por volta atraves de divisor para aproximadamente 3 V.

## Valores ainda nao unicos no repositorio

Os scripts manuais registram 1 kHz e 5 kHz, enquanto o documento compara a ondulacao em 1 kHz
e 20 kHz. A curva duty/velocidade, o duty maximo e qual nivel de Reverse corresponde ao sinal
negativo de cada joint tambem nao aparecem consolidados. O backend real exige esses valores e
nao possui defaults para eles.

## Requisitos de execucao

- API GPIO v2 do kernel em `/dev/gpiochip0`;
- PWM exportado em `/sys/class/pwm/pwmchip0`;
- overlay roteando canal 0 ao BCM18 e canal 1 ao BCM13;
- permissao do usuario do `controller_manager` para GPIO e PWM;
- `arm_hardware=true` e `calibration_validated=true` no `ros2_control`.

Configurar o backend nao aciona throttle: ele exporta PWM, solicita as linhas GPIO e aplica
imediatamente PWM zero com L-Brake ativo. A cada alteracao, a ordem e PWM zero, direcao/freio e
somente depois o novo duty.

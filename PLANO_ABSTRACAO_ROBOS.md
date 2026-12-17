# Plano de implementação: MiniHema e Hema V4

Data: 15/12/2026. Branch: `codex/robot-platform-abstraction`, criada a partir de
`improve-speed-control` no commit `4185e03`.

Este documento registra a análise e a proposta de implementação. O código de operação
dos robôs ainda não foi alterado. A entrega pretendida é iniciar ambos pelo mesmo
comando e trocar o robô editando apenas `robot_config.yaml`, na raiz do repositório.

## 1. Evidências e diferenças relevantes

Foi lido o PDF [Documentação Técnica Modular 1, Flavio de Carvalho Cremaschi](<Documentação flavio/HemaBot_V4_Documentacao_Modulo_1 (3).pdf>),
com 27 páginas, datado de 12/12/2026. As tabelas e os esquemas das páginas 19, 20 e
22 a 25 também foram inspecionados visualmente. A análise de código usa os arquivos
ativos em `src/`; cópias de ensaios e backups da raiz não definem a configuração atual.

| Aspecto | MiniHema atual | Hema V4 / implicação |
| --- | --- | --- |
| Acionamento | L298N, GPIO de direção e `softPwm`, via wiringPi | Brushless com controladores de bicicleta; throttle analógico por PWM filtrado em RC e comando Reverse |
| Realimentação | Encoder óptico de um canal, 12 pulsos/volta | Um Hall derivado por roda, 15 pulsos/volta medidos no PDF; também não mede o sentido real |
| Cinemática | `diff_drive_controller`, raio efetivo 0,0332 m e separação 0,169 m | Duas rodas motrizes e quatro rodízios passivos; CAD: raio 0,07937085 m e separação 0,40951144 m |
| Descrição | `d_hospital_description` | `hema_description`; dimensões provenientes de `config/cad_parameters.yaml` |
| Convenções | YAML troca `left_wheel_joint` e `right_wheel_joint` | Frente física em -X e esquerda física em -Y do CAD; não copiar nomes ou sinais diretamente |
| Controle ROS | `/cmd_vel` -> mux -> yaw hold opcional -> controlador diferencial -> rodas | Simulação atual usa `/wheel_controller/commands` em rad/s, sem odometria própria; falta integrar controle diferencial e hardware físico |
| Sensores | MPU6050, RPLidar; EKF e SLAM/Nav2 disponíveis | PDF mantém MPU6050 e acrescenta ADS1115, dois ACS712 e seis VL53L0X; CAD contém LiDAR simulado |

Fontes principais do repositório:

- `src/firmware_minihema/src/minihema_hardware.cpp`, `motor_encoder.c`, `KeyesDriver.c` e `wheel.cpp`.
- `src/firmware_minihema/src/wheel_speed_controller.cpp` e seus testes.
- `src/d_hospital_description/urdf/ros2_control.xacro` e `d_hospital_core.xacro`.
- `src/minihema_launch/launch/minihema_launch.py`, `config/controllers.yaml` e `scripts/yaw_hold.py`.
- `src/hema_description/urdf/{robot.urdf,robot_core,gazebo_config}.xacro`, `config/cad_parameters.yaml` e `docs/ENGINEERING.md`.
- `src/d_hospital_navigation2/config/{ekf,nav2_params}.yaml`.

Os números efetivos de controle do MiniHema diferem do raio visual de 0,031 m no
URDF. A migração deve preservar a calibração efetiva, documentando a diferença.
Massa estimada, limites de 12 N.m/12 rad/s e parâmetros do LiDAR do Hema são
hipóteses de simulação, não limites identificados dos motores e sensores físicos.

## 2. O que pode ser compartilhado

Manter o controle diferencial, teleoperação, arbitragem de comandos, odometria,
localização, SLAM e Nav2. Esses componentes passam a receber geometria, limites,
tópicos, quadros e parâmetros de sensores do perfil selecionado.

Extrair como biblioteca C++ independente de ROS/GPIO os algoritmos úteis de
`WheelSpeedController`, estimativa por período de pulso, filtro, anti-windup e
limitação proporcional das duas velocidades. Tornar a correção específica da roda
direita entre 2,5 e 3,6 rad/s uma calibração explícita e opcional do MiniHema.

Reaproveitar a estrutura de aquisição assíncrona e validação de amostras da MPU6050,
parametrizando barramento, endereço, montagem, offsets, covariâncias e tópicos.
Reaproveitar o núcleo de yaw hold, retirando dependências de nomes fixos de juntas,
arquivo do MiniHema, sinal fixo da IMU e ganhos embutidos no launch.

As calibrações não são transferíveis entre motores: o duty de partida de 0,26 do
MiniHema e os cerca de 1,3 V de partida no Hema não identificam o mesmo modelo,
mesmo que 1,3/5 também resulte em 0,26. Cada roda e sentido precisam de medição.

## 3. Arquitetura proposta

```text
robot_config.yaml -> validação e resolução do perfil -> URDF + parâmetros ROS
                                                       |
teleop / Nav2 -> twist_mux -> yaw_hold opcional -> diff_controller
                                                       |
                                  juntas: velocity [rad/s]
                                                       |
                          hema_hardware/DifferentialDriveHardware
                                                       |
                                      contrato DriveBackend
                                       /               \
                            MinihemaL298nBackend   BicycleAnalogBackend
                            L298N + encoder        throttle + Reverse + Hall
```

Usar um único `SystemInterface` compartilhado para o ciclo de vida ROS e para
exportar comandos `velocity` e estados `position`/`velocity`. Selecionar a
implementação de `DriveBackend` por identificador registrado em `pluginlib`.
Cada implementação recebe velocidades de roda em rad/s e encapsula aquisição,
controle de velocidade, conversão elétrica e sequência de acionamento. A biblioteca
de controle é composta nessas implementações, sem depender de GPIO.

Contrato mínimo proposto:

| Operação/dado | Responsabilidade |
| --- | --- |
| `configure(config)` | Validar capacidades e recursos; adquirir GPIO/PWM sem partir o motor |
| `activate()` | Entrar em estado parado, limpar integrais e referências antigas |
| `read_state()` | Retornar posição em rad, velocidade em rad/s, instante monotônico, validade e falhas por roda |
| `write_velocity(left, right)` | Aplicar referências limitadas; rejeitar NaN/Inf e operar sem espera bloqueante |
| `stop(reason)` / `deactivate()` | Retirar comando conforme capacidades reais, cancelar inversão e limpar controle |
| `capabilities()` | Declarar freio disponível, direção medida ou inferida e tipos de telemetria |

A posição acumulada com sensor de um canal terá sentido inferido, explicitado nos
diagnósticos. Não apresentar comando como velocidade medida, nem publicar esforço
como medido sem sensor adequado. Corrente de entrada do driver não é corrente de
fase nem torque da junta. `pwm_count` continua como diagnóstico específico; os
contratos comuns usam unidades físicas e validade da amostra.

Na simulação, o Gazebo fornece seu próprio `SystemInterface`, mantendo o mesmo
controlador diferencial e os mesmos tópicos. Não instanciar o driver físico ou um
segundo `controller_manager` dentro da simulação.

## 4. Configuração única na raiz

Criar `robot_config.yaml` com `schema_version`, `active_robot`, `mode` e dois
perfis versionados. O seletor muda entre `minihema` e `hema`; os perfis contêm os
valores específicos. Não selecionar o robô por `if robot == ...` espalhados pelos
nós: a seleção acontece no carregador e na fábrica de implementações.

Exemplo parcial de formato, ainda não executável:

```yaml
schema_version: 1
active_robot: minihema            # Trocar apenas para hema depois de calibrado.
mode: real                       # real, mock ou simulation
robots:
  minihema:
    description_package: d_hospital_description
    drive_backend: minihema_l298n/MinihemaL298nBackend
    geometry:
      effective_wheel_radius_m: 0.0332
      effective_wheel_separation_m: 0.169
    drive:
      pulses_per_wheel_rev: 12
      control_rate_hz: 20
      # Migrar aqui pinos, mapeamento atual, filtro e ganhos ativos do xacro.
  hema:
    description_package: hema_description
    drive_backend: hema_bicycle/BicycleAnalogBackend
    geometry:
      source_package: hema_description
      source_file: config/cad_parameters.yaml
      wheel_radius_multiplier: 1.0
      wheel_separation_multiplier: 1.0
    drive:
      gpio_numbering: bcm
      pulses_per_wheel_rev: 15
      command_output: pwm_rc_analog
      ignition_control: manual
      brake_available: false      # Montagem atual descrita na página 3.
      left:  {pwm_gpio: 13, reverse_gpio: 16, hall_gpio: 21}
      right: {pwm_gpio: 18, reverse_gpio: 23, hall_gpio: 25}
      calibration_status: pending
      pwm_frequency_hz: null      # Definir após validar geração e ondulação.
      throttle_stop_v: null
      throttle_max_v: null
      # Acrescentar curvas por roda/sentido, polaridade e limites medidos.
```

O arquivo completo terá também montagem da IMU, limites lineares/angulares e de
aceleração, timeouts, política de perda de medição, sensores habilitados, footprint,
EKF e parâmetros de navegação. Campos pendentes bloqueiam `real` para o Hema;
`mock` e `simulation` não exigem calibração elétrica, mas exigem geometria válida.

O carregador deve rejeitar perfis desconhecidos, chaves inválidas, valores não
finitos, pinos repetidos, unidades incoerentes, limites contraditórios e recursos
pedidos sem suporte. Resolver caminhos relativos à localização do YAML, nunca ao
diretório corrente. Resolver recursos de pacotes pelo índice ament.

Um script de entrada na raiz, `start_robot.sh`, localiza o YAML pelo seu próprio
caminho e passa `config:=<caminho absoluto>` para `hema_bringup/robot.launch.py`.
Assim, editar o YAML tem efeito na próxima inicialização, sem editar código ou
recompilar. Para execução só com pacotes instalados, aceitar explicitamente
`config:=...`; não depender de um caminho do computador do desenvolvedor.

Gerar os parâmetros dos controladores, EKF, mux, yaw hold e Nav2 a partir da mesma
configuração resolvida. Se o simulador exigir um arquivo de parâmetros, gerar uma
cópia por execução e registrar seu caminho. Não manter YAML gerado à mão como
segunda fonte de verdade. Registrar perfil, versão e hash da configuração usada.

## 5. Implementação específica do driver de bicicleta

Conforme páginas 19 a 25 do PDF:

| Sinal | Esquerdo (LD) | Direito (RD) | Tratamento |
| --- | --- | --- | --- |
| PWM que alimenta o filtro RC | BCM13 | BCM18 | Saída analógica em J4-5 / J4-4; PWM direto de J5-6/J13-6 não atende ao driver atual |
| Reverse | BCM16 | BCM23 | 5 V/aberto: anti-horário; GND: horário; relação com avanço depende da montagem de cada roda |
| Hall | BCM21 | BCM25 | 15 pulsos/volta; estimativa por período entre bordas iguais |
| STOP previsto | BCM20 | BCM24 | L-Brake ativo em nível baixo, apenas se ligado e validado |
| Ignition | Chave S2 | Chave S1 | Habilitação mecânica; não existe controle de Ignition por software documentado |

Implementar PWM com temporização adequada à saída analógica, sem reaproveitar
automaticamente o `softPwm` atual. O PDF estima bem menos ondulação em 20 kHz que
em 1 kHz, mas isso não define uma frequência final validada. Verificar dois canais
simultâneos, recursos disponíveis no Raspberry, jitter e tensão com o driver conectado.
Escolher o provedor Linux/PWM após essa verificação; encapsulá-lo no backend.

Converter a saída do controle de velocidade em throttle calibrado, com tensão de
parada separada da tensão mínima de partida e da máxima admissível. A aproximação
`Vout = 5 * duty` e os 1,3 V de partida são referências do PDF, não calibração
completa. Não assumir que throttle controla velocidade em malha fechada: identificar
a resposta real do conjunto e ajustar o PI externo para ela.

Criar sequência não bloqueante de inversão: retirar throttle, aguardar desaceleração
e intervalo de ausência de pulsos validado, trocar Reverse e retomar gradualmente.
Manter o sentido inferido anterior durante a desaceleração. Um único Hall não
permite confirmar sentido, nem distinguir perfeitamente repouso de falha de sensor;
expirar a espera deve produzir falha, sem forçar uma inversão.

Separar ausência esperada de pulsos na partida de perda de feedback em movimento.
O algoritmo atual do MiniHema aumenta o PI quando deixa de receber pulsos por muito
tempo; essa política não deve ser herdada automaticamente pelo Hema. Definir tempo
máximo de partida, limite de saída e ação de falha do perfil antes da operação real.

Incluir timeout explícito de `/cmd_vel`, parada nos estados de erro/desativação e
controle da idade das referências dentro do backend. Um aviso de loop travado, como
existe hoje, não interrompe o acionamento. Validar o comportamento em travamento do
processo e perda de alimentação; um watchdog no mesmo processo não garante parada
se esse processo morrer. Caso a montagem não ofereça mecanismo independente, essa
limitação deve permanecer registrada, sem prometer freio ou corte remoto inexistente.

O PDF tem duas divergências a confirmar na montagem: página 3 informa ausência de
L-Brake/STOP, mas a tabela da página 24 apresenta sua ligação; página 23 menciona
alimentação do buffer LD pela PCB, enquanto página 22, tabela da página 24 e o esquema
LD apontam 5 V do driver. Manter `brake_available: false` até confirmar a ligação e
não depender desses sinais para aceitar movimento antes da validação elétrica.

## 6. Descrição, referenciais e navegação

Adicionar um modo de integração ao `hema_description` que normalize o conjunto para
X à frente, Y à esquerda e Z acima, preservando o modo CAD existente para comparação.
Transformação CAD, escolha das juntas físicas esquerda/direita e sinais dos eixos
devem ser corrigidos juntos: apenas girar `base_footprint` ou trocar os GPIOs não
resolve a relação entre movimento, estados de juntas, visualização e odometria.
Testar explicitamente os sinais de avanço, ré e giro em relação à abertura do LiDAR.

Acrescentar `base_footprint` e a montagem física parametrizável da IMU ao modelo
integrado. No modo real, gerar `ros2_control` para as duas rodas atuadas e a IMU;
rodízios e corrediças continuam passivos. `backend:=none` hoje não gera interfaces
reais, portanto será necessário um ramo físico separado. Estados de juntas passivas
sem sensor não podem ser apresentados como medidos.

Na integração de navegação, trocar o controlador direto das rodas do Hema por
`diff_controller`. Preservar o modo de comandos diretos apenas para diagnóstico
explícito, sem dois controladores disputando as mesmas interfaces de velocidade.

Manter `/cmd_vel`, `/cmd_vel_joy`, `/scan`, `/joint_states`, `/diff_controller/odom`
e `/odom` como contrato externo comum. Parametrizar o tópico da IMU, com remapeamento
compatível com o MiniHema. O EKF será o único publicador de `odom -> base_footprint`
quando habilitado; sem EKF, essa responsabilidade passa ao controlador diferencial.
Revisar a máscara atual do EKF: ela solicita velocidade linear de uma mensagem IMU,
que não fornece essa grandeza. Usar somente medidas realmente disponíveis.

O footprint circular atual de raio 0,15 m não representa o Hema, cujo envelope de
base no CAD é aproximadamente 0,627 x 0,555 m. Gerar footprint do perfil a partir da
geometria transformada, incluindo saliências e margem validada. Retunar velocidade,
aceleração, frenagem e inflação do Nav2. A cobertura de 180 graus do LiDAR simulado
não equivale a sensor traseiro; declarar e integrar cobertura real dos sensores.

## 7. Sensores adicionais sem acoplar o movimento

Em uma etapa posterior ao acionamento comum:

- ADS1115: barramento/endereço configuráveis; confirmar 0x48 na montagem. Bateria
  em A1, fator nominal 13; corrente esquerda em A2 e direita em A3. Configurar PGA
  por canal conforme PDF e aplicar calibração de ganho/offset de cada sensor.
- ACS712: usar valores nominais apenas como ponto de partida; publicar diagnóstico
  de corrente por ramal e telemetria de bateria. Não tratá-los como sensores de torque.
- VL53L0X: inicialização sequencial de seis módulos por XSHUT BCM10/9/11/5/6/19,
  endereços exclusivos, por exemplo 0x30 a 0x35, reassinalados a cada reinício. Publicar
  `sensor_msgs/Range` com TF e limites reais por sensor. Evitar disputa desses pinos
  com SPI e validar endereços, pinagem e recursos no carregador.
- MPU6050: confirmar 0x68/0x69 e montagem; converter dados para os referenciais
  comuns. Não reutilizar `imu_yaw_sign=-1` e offsets do MiniHema sem conferir.

Manter aquisição de I2C fora da rotina crítica dos motores. Os nós compartilham o
barramento com coordenação das sequências de inicialização e acesso a cada dispositivo,
sem bloqueio longo do ciclo de controle. Sensor desabilitado não deve impedir o build
ou iniciar processos que acessem seus GPIOs. Falhas seguem a política de capacidade
definida no perfil, em vez de serem ocultadas como medida zero.

## 8. Organização prevista de pacotes e arquivos

| Local | Mudança proposta |
| --- | --- |
| `robot_config.yaml`, `start_robot.sh` | Configuração e entrada únicas na raiz |
| `src/hema_bringup` | Carregador, validação de esquema, resolução de perfis e launch compartilhado; pacote Python sem dependência obrigatória de wiringPi |
| `src/hema_drive_core` | Biblioteca C++ pura de estimativa e controle, com calibrações por roda/sentido |
| `src/hema_hardware` | `DifferentialDriveHardware`, contrato dos backends e diagnósticos comuns |
| `src/hema_minihema_backend` | L298N, encoder e dependência exclusiva de wiringPi |
| `src/hema_bicycle_backend` | PWM filtrado, Reverse, Hall e sequência de inversão |
| `src/hema_sensors` | IMU reutilizável e extensões ADS1115/ToF, com dependências opcionais apropriadas |
| `src/firmware_minihema` / `src/minihema_launch` | Entradas compatíveis delegam ao código comum durante a migração |
| `src/hema_description` / `src/d_hospital_description` | Aceitar parâmetros resolvidos, separar hardware de geometria e oferecer integração comum |
| `src/d_hospital_navigation2` / `src/d_hospital_teleop` | Manter os nós e algoritmos, receber parâmetros resolvidos do perfil |

Configuração em tempo de execução seleciona implementações já instaladas. Ela não
substitui a instalação de dependências do hardware escolhido. Separar pacotes e
documentar build por seleção de pacotes para permitir simulação/mock em PC sem
wiringPi ou GPIO de Raspberry.

Estado atual nesta branch: `hema_drive_core` contém o contrato C++ puro e
`hema_bicycle_backend` contém a máquina de estados testável de throttle, Hall e Reverse.
`hema_hardware` implementa a interface elétrica Linux/Raspberry para GPIO v2, PWM por sysfs e
contagem dos pulsos Hall. O acesso físico continua bloqueado por padrão e requer
`arm_hardware=true` e calibração explicitamente validada.

O pacote `hema_hardware` fornece o `SystemInterface` comum, uma I/O `bicycle_fake` para testes
de ciclo de vida e a I/O `bicycle_analog` para o Raspberry. A variante Xacro
`backend:=hardware_fake` liga o plugin somente às duas rodas. O perfil real ainda não seleciona
`bicycle_analog`, porque frequência PWM, polaridades e curvas duty/velocidade finais não aparecem
de forma única nas fontes versionadas.

O launch `hema_bringup/hardware_fake.launch.py` integra esse plugin ao
`controller_manager`, `diff_drive_controller` e ao contrato comum `/cmd_vel`/`/odom`, sem
Gazebo e sem acesso elétrico. Ele é um ensaio em memória, não um modo real do perfil.

O mapeamento físico consolidado e os campos de calibração obrigatórios estão em
`src/hema_hardware/config/hema_v4_bicycle_reference.yaml`. O procedimento e as condições para
habilitar a montagem estão em `src/hema_hardware/docs/PHYSICAL_IO.md`. Até esses campos receberem
valores medidos, não criar um launch real com valores presumidos.

## 9. Sequência de implementação e critérios de aceite

| Etapa | Entrega | Critério para avançar |
| --- | --- | --- |
| 1. Preservar a referência | Registrar valores ativos do MiniHema, tópicos, TF, saídas e ensaios atuais; inventariar montagem do Hema | Calibração e comportamento de referência rastreáveis; divergências do PDF listadas |
| 2. Configuração e launch | Esquema, `robot_config.yaml`, resolução, comando único e modo mock | Selecionar ambos editando só o YAML; erro de perfil ou pinos não inicia hardware; edição dispensa rebuild |
| 3. Núcleo e backend MiniHema | Extrair algoritmos, encapsular GPIO e manter entradas legadas | Testes existentes continuam passando; ensaio no MiniHema mantém controle, sinais e odometria de referência |
| 4. Hema simulado integrado | Referenciais normalizados, `diff_controller`, geometria e footprint do Hema | Mesmo `/cmd_vel` move ambos; avanço/ré/giro e TF corretos; sem segundo manager ou conflito de controladores |
| 5. Backend de bicicleta | PWM/RC, Hall, Reverse, estados de parada/inversão/falha; calibração por roda e sentido | Medir tensões/ondulação, pulsos, polaridades e resposta em rodas suspensas; depois identificar e validar sob carga |
| 6. Localização e navegação | IMU parametrizada, EKF, yaw hold opcional e parâmetros Nav2 por perfil | Odometria e rotação coerentes com distância/ângulo medidos; um único publicador de TF; limites e parada medidos |
| 7. Sensores auxiliares e documentação | Corrente, bateria, seis ToF, diagnóstico e guia de migração | Reinicialização e falha de sensor verificadas; configuração explica capacidades e calibrações de cada robô |

Etapas 2 a 4 podem avançar sem o Hema físico. A etapa 5 exige a montagem para
definir tensão de repouso, faixa máxima de throttle, curva por roda/sentido,
polaridade, tempo de inversão, frequência PWM e resposta em perda de comando.
A disponibilização da navegação no Hema depende dessa etapa validada.

## 10. Validação planejada

- Testes existentes do controlador e da calibração, preservados como regressão.
- Testes de contrato para os dois backends com GPIO/PWM simulados e relógio injetado:
  zero, NaN/Inf, saturação, medição atrasada, falha de Hall, inversão e ciclo de vida.
- Testes do carregador: perfis completos, colisões de pinos, endereços I2C, seleção
  indisponível, caminhos fora do diretório corrente e aplicação de alterações sem build.
- Verificação estrutural das variantes Xacro já existentes e das novas variantes
  físicas/simuladas; sinais de rodas, IMU e geometria coerentes com o perfil.
- Teste ROS de ponta a ponta por perfil: `/cmd_vel` -> rodas -> odometria/TF,
  parada por timeout e desligamento. Fazer isso em mock/simulação antes do hardware.
- Ensaios físicos em progressão: rodas suspensas, baixa velocidade, carga real e
  navegação. Registrar distância e ângulo medidos, erro em regime, acomodação,
  overshoot e distância de parada. Fixar tolerâncias antes de aceitar os resultados,
  com base na referência do MiniHema e nos limites medidos do Hema.

Primeiro alvo: ROS 2 Humble, acompanhando a implantação atual do MiniHema. Preservar
os modos existentes de `hema_description`; a portabilidade do novo hardware/bringup
para Jazzy será validada separadamente, sem presumir APIs ou parâmetros idênticos.

## 11. Referências de arquitetura

- [diff_drive_controller, ROS 2 Humble](https://control.ros.org/humble/doc/ros2_controllers/diff_drive_controller/doc/userdoc.html):
  interface de velocidade, odometria, geometria e timeout de comando.
- [Componentes de hardware, ros2_control Humble](https://control.ros.org/humble/doc/ros2_control/hardware_interface/doc/writing_new_hardware_component.html):
  plugins, ciclo de vida, `read()` e `write()`.

Próxima entrega sugerida: registrar os resultados finais da calibração elétrica no perfil,
adicionar a variante Xacro/launch real e executar a sequência de ensaios com rodas suspensas.

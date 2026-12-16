# hema_bringup

Fundacao comum para selecionar e validar os perfis do MiniHema e do Hema V4.

O arquivo `robot_config.yaml`, na raiz do repositorio, e a fonte de configuracao. O estado
inicial e deliberadamente seguro: `active_robot: minihema` e `mode: mock`. O modo mock publica
somente a descricao e os estados padrao das juntas; ele nao inicia `controller_manager`, plugins
fisicos, GPIO ou motores.

## Validar sem iniciar ROS

Depois de compilar e carregar o workspace:

```bash
ros2 run hema_bringup validate_robot_config /caminho/para/robot_config.yaml
```

Durante o desenvolvimento, a validacao pura tambem pode ser executada diretamente:

```bash
PYTHONPATH=src/hema_bringup python3 -m hema_bringup.cli robot_config.yaml
```

## Iniciar o perfil mock

Passe o caminho explicitamente para que a edicao do YAML tenha efeito sem recompilar:

```bash
ros2 launch hema_bringup robot.launch.py config:="$PWD/robot_config.yaml"
```

Para visualizar o Hemazao, altere apenas `active_robot: hema`, mantendo `mode: mock`.
`mode: real` para o Hemazao e recusado enquanto as pendencias eletricas listadas no perfil nao
forem resolvidas.

## Simulacao comum

Altere `mode: simulation` e mantenha o perfil desejado em `active_robot`. No primeiro alvo,
ambos usam Gazebo Classic/ROS 2 Humble e o `diff_drive_controller` do proprio perfil:

```bash
ros2 launch hema_bringup robot.launch.py \
  config:="$PWD/robot_config.yaml" gui:=false
```

O launch expande explicitamente o Xacro simulado, cria um unico `controller_manager` pelo plugin
do Gazebo e ativa os controladores na ordem declarada. `mode: real` continua recusado e nenhum
backend fisico e carregado por este pacote.

## Contrato comum de movimento

No modo `simulation`, os dois perfis oferecem a mesma interface externa:

- entrada `geometry_msgs/Twist` em `/cmd_vel`;
- odometria `nav_msgs/Odometry` em `/odom`;
- TF `odom -> base_footprint` publicado pelo controlador diferencial;
- parada explicita apos 0,5 s sem comando, alem do timeout do proprio controlador.

O `motion_gateway` recusa valores nao finitos e movimentos que nao sejam diferenciais, limita
`linear.x` e `angular.z` conforme o perfil e encaminha o comando ao controlador. Os limites do
MiniHema preservam os valores validados da configuracao de navegacao. Os limites do Hemazao sao
conservadores para simulacao e nao representam calibracao nem liberacao dos motores reais.

Exemplo:

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.1}, angular: {z: 0.0}}"
```

## Ensaio integrado do hardware falso do Hemazao

O launch dedicado abaixo inicia `ros2_control_node`, `joint_state_broadcaster`,
`diff_controller` e `motion_gateway` sem Gazebo e sem acessar GPIO/PWM:

```bash
ros2 launch hema_bringup hardware_fake.launch.py
```

Ele usa `hema_hardware/DifferentialDriveHardware` com `backend=bicycle_fake`. O fluxo externo
permanece `/cmd_vel` e `/odom`, mas posição e velocidade das rodas existem somente em memória.
O launch não consulta nem altera `mode: real`; o backend físico `bicycle_analog` continua bloqueado.

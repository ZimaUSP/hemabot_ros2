# Passagem de trabalho: LiDAR, mapeamento e navegação do MiniHema

Sessão de 2026-12-15, 17h às 20h. Escrito para quem assume o trabalho sem ter acompanhado a sessão.

## 1. Resumo

- **LiDAR e mapeamento funcionam.** O melhor mapa da sala tem paredes retas, e o SLAM errou 4 cm no fim de um percurso de 5,6 m.
- **O robô se localiza no mapa**, com erro típico de 7 cm em linha reta e até 21 cm nos giros (mapa de 5 cm, medido por gravação).
- **O robô ainda não navegou sozinho.** A configuração do Nav2 só foi testada em um robô simulado, onde ele andou 88 cm, travou a 16 cm do destino e desistiu.
- **O código de hoje está no GitHub**, na branch `improve-speed-control` (`320bc35`, `960b97e` e `bae02bf`). As gravações e ferramentas só existem no cartão da Raspberry `.156`.
- **A IMU e o encoder direito falham de vez em quando**, sem causa encontrada. São o maior risco de qualquer teste com movimento.

## 2. Comece por aqui

1. Acesse o robô: `ssh hemabot@192.168.1.156`, na mesma rede. Peça a senha a quem está passando o trabalho e instale a sua chave com `ssh-copy-id`.
2. Confirme a placa com `hostname -I`. Existe uma **segunda Raspberry clonada em `192.168.1.155`**, com o mesmo nome e a mesma chave de host.
3. Em `~/hemabot_ros2`, branch `improve-speed-control`, confira com `git log -1` se está no commit `bae02bf`. O robô não tem login do GitHub salvo: para enviar commits feitos nele, é preciso autenticar.
4. Siga os próximos passos da seção 6.

### Regras de segurança

- **A frente física do robô é `linear.x` negativo.** No teclado, `,` anda para a frente e `i` anda de ré.
- Use sempre `ROS_LOCALHOST_ONLY=1` e o mesmo `ROS_DOMAIN_ID` em todos os terminais. Sem isso, os comandos podem chegar à placa `.155`. Nesta sessão, um teclado aberto sem essas variáveis não comandou o robô.
- Avise quem estiver por perto antes de ligar os motores. O controle do robô não tem parada automática por obstáculo.
- Depois de ligar, deixe o robô parado por 5 s, para ele medir o erro da IMU.

## 3. O que foi testado

| Teste | Resultado |
|---|---|
| LiDAR (RPLIDAR A1, `/dev/ttyUSB0`) | Bom: 7,5 Hz, 360°, orientação coerente com o movimento |
| Reta de 1 m, 1ª tentativa | Abortada: o encoder direito não contou e o robô virou 41° |
| Reta de 1 m, 2ª tentativa | Boa: LiDAR 0,99 m, SLAM 1,00 m, odometria 1,05 m |
| Volta 1 (antes das correções) | Mapa reconhecível, paredes com 10 a 30 cm de espessura |
| Volta 2 | **Mapa inutilizável**: a IMU ficou sem dados em 44 de 81 s, e a sala saiu desenhada duas vezes |
| Volta 3 | **Boa**: IMU sem falhas, SLAM com erro de 4 cm e 0,5° |
| Localização (AMCL), dirigindo 4,7 m | Não se perdeu, mas errou até 24 cm; o critério era 15 cm |
| Localização repetida por gravação, mapa de 5 cm | Erro típico de 7 cm, máximo de 21 cm, sempre na meia-volta |
| Nav2 no robô simulado, destino a 1 m | Sai para a frente; **não chega**: trava a 16 cm |
| Parada pelo teclado, no robô simulado | Funciona, por tecla e também se o programa cair |

A referência dessas medidas é o LiDAR, comparado com ele mesmo ou com o mapa. Ela tem alguns centímetros de incerteza. As voltas foram de ida e volta pelo mesmo caminho: **um circuito em volta de algo ainda não foi testado**.

## 4. Mudanças no código (commits `320bc35`, `960b97e` e `bae02bf`)

| Mudança | Arquivos | Situação |
|---|---|---|
| Desconto do erro do giroscópio, medido com o robô parado | `minihema_launch`: `src/valid_imu_broadcaster.cpp`, `include/minihema_launch/gyro_bias_estimator.hpp`, `test/`, `CMakeLists.txt`, `package.xml`, `config/controllers.yaml` (`bias_wheel_joints`) | 6 testes passam. Deriva parado caiu de 6,6°/min para 0. Validado em movimento na volta 3 |
| EKF usa o giro das rodas se a IMU sumir | `config/controllers.yaml`: último valor de `twist_covariance_diagonal`, de 1000 para 0,2 | Validado por gravação: na volta 2, o giro final passou de −169° para −5° (real: +1°). **Não testado andando** com a IMU falhando |
| SLAM cria mapa novo por padrão, com relógio real | `d_hospital_slam`: `config/mapper_params_mapping.yaml` (novo), `launch/online_async_launch.py` | Validado. **Na simulação, agora é preciso passar `use_sim_time:=true`** |
| Botão de SLAM do aplicativo usa esse arquivo | `minihema_launch/scripts/minihema_api.py` | **Não testado** |
| Nav2 com os limites do robô real | `d_hospital_navigation2/config/nav2_params_minihema.yaml` (novo) | Só no simulador; **ainda não chega ao destino** |
| Parada pelo teclado, com prioridade sobre a navegação | `minihema_launch/scripts/parada_teclado.py` (novo) e `CMakeLists.txt` | Só no simulador |

A pasta `calib_pi/mapeamento_2026-12-15/` ficou fora dos commits de propósito: são 120 MB de gravações e ferramentas, que só existem no cartão do robô. Copie-a para um PC.

## 5. Problemas conhecidos

1. **IMU (MPU6050) intermitente.** Parou de responder uma vez com o robô parado. Após reencaixar os fios, respondeu 1200 de 1200 consultas, mas falhou de novo andando na volta 2. Nas voltas seguintes não falhou, sem novo conserto. Suspeitas: fio frouxo com a vibração, ou interferência dos motores. SDA é o pino físico 3 e SCL, o 5.
2. **Encoder direito falhou uma vez** (GPIO 6, pino físico 31): zero pulsos em um trajeto inteiro. O controle acelerou essa roda sem saber, e o robô virou. Não se repetiu.
3. **O centro do robô está errado no modelo.** Nas gravações de três giros, ele gira em um ponto 12 a 13 cm atrás do `base_footprint`. No modelo, o eixo das rodas já aparece 5,7 cm fora dele. O resto sugere que o LiDAR está cerca de 6 cm à frente do eixo, e não em cima dele. Provavelmente causa boa parte do erro de posição nos giros. **Meça a distância do eixo das rodas ao centro do LiDAR** antes de corrigir `base_joint` e `lidar_joint` em `d_hospital_description`.
4. **O robô trava em alguns giros**, por até 4 s, e gira a uns 0,28 rad/s quando se pede 0,5. Combina com os cerca de 2,1 V medidos nos motores em 2026-12-10.
5. **O programa conta cada pulso do encoder duas vezes.** A configuração de 12 pulsos por volta só faz sentido se o disco tiver 6 marcas; falta contar. Não corrija isoladamente: a calibração das rodas foi feita assim.
6. **O arquivo de localização do `slam_toolbox` não abre o mapa**, porque `$HOME` não é expandido em `map_file_name`. Não afeta o AMCL.
7. **O mapa tem pontos soltos na sala**, perto da partida. Não se sabe se são móveis ou pernas. Eles deixam a rota de 1 m com até 14 cm de curva.

## 6. Próximos passos

1. **Copiar `calib_pi/mapeamento_2026-12-15/` do robô para um PC.**
2. **Consertar a ligação da IMU** e prender o conector do encoder direito.
3. **Fazer o Nav2 chegar ao destino no simulador.** Três ajustes estavam em comparação quando a sessão foi interrompida, **sem resultado**: T1 (sem `GoalAlign`), T2 (`forward_point_distance` de −0,3) e T3 (T2 com giro mais lento e horizonte maior). Os três usam tolerância de 15 cm.
4. **Testar a parada com os motores ligados e as rodas no ar.**
5. **Primeiro destino real: 1 m em linha reta**, com uma pessoa na tecla de parada. Quem conduziu a sessão aceitou o erro atual de localização **só para esse teste**.
6. **Corrigir o centro do robô** (problema 3) e refazer o mapa, antes de navegar com curvas.
7. Depois: circuito fechado maior e alimentação dos motores.

O robô mede 29,5 × 20 cm. O contorno no Nav2 está maior de propósito, porque a posição do chassi em relação ao centro ainda é incerta.

## 7. Como repetir

Em cada terminal, no robô:

```bash
cd ~/hemabot_ros2
source /opt/ros/humble/setup.bash && source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=77
```

**Mapear:**

```bash
ros2 launch minihema_launch minihema_launch.py              # terminal 1
ros2 launch d_hospital_slam online_async_launch.py          # terminal 2
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.12 -p turn:=0.5   # terminal 3
ros2 run nav2_map_server map_saver_cli -f ~/meu_mapa        # terminal 4, ao terminar
```

**Testar só a localização** (com o terminal 1 ligado e sem o SLAM):

```bash
ros2 launch d_hospital_navigation2 localization_launch.py use_sim_time:=false \
  map:=$HOME/hemabot_ros2/calib_pi/mapeamento_2026-12-15/mapa_volta3_5cm.yaml
python3 calib_pi/mapeamento_2026-12-15/ferramentas/claude_acha_pose.py --define   # acha a posição inicial
```

**Nav2 no simulador** (não usa os motores; não rode com o robô ligado pelo terminal 1):

```bash
F=calib_pi/mapeamento_2026-12-15/ferramentas
cp $F/claude_* $F/teclado.sh /tmp/ 2>/dev/null; cp -r $F/claude_nav /tmp/
xacro install/d_hospital_description/share/d_hospital_description/urdf/d_hospital.xacro > /tmp/claude_hema.urdf
bash /tmp/claude_nav/ajusta.sh T1     # ou T2, T3
```

As ferramentas esperam estar em `/tmp`, que é apagado quando o robô desliga; por isso a cópia. `vai1m.py` envia o destino de 1 m e interrompe se perder a IMU, o LiDAR ou a contagem das rodas, se houver obstáculo a menos de 35 cm ou se a parada for acionada. **Ele nunca foi usado no robô real.**

## 8. Onde está cada coisa

No robô, em `~/hemabot_ros2/calib_pi/mapeamento_2026-12-15/`:

| Arquivo | Conteúdo |
|---|---|
| `mapa_volta3_5cm` (`.pgm`, `.yaml`) | **Mapa recomendado**, células de 5 cm |
| `mapa_volta3_1851` | Mesma volta, 10 cm, com `.posegraph` e `.data` para reabrir no SLAM |
| `mapa_volta_fechada_1840` | Volta 2, com defeito. **Não usar** |
| `claude_volta_181019`, `_183616`, `_184825`, `_190559` | Gravações (rosbag): volta 1, volta 2, volta 3 e teste de localização |
| `ferramentas/` | Scripts de teste e de análise |
| `documentos/` | Este relatório, o da calibração de 2026-12-14 e as imagens dos mapas |

**Estado ao encerrar:** nada rodando no robô, motores sem comando, robô ainda ligado.

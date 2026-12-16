# Testes Nav2 — 15/12/2026

Robô: `hemabot@192.168.1.156` (também anuncia `192.168.1.245`).
Commit local e no robô: `bae02bf`.

## Encerramento solicitado — última localização e tentativa

O usuário pediu nova localização, mais uma execução e, em seguida, o encerramento dos testes.

- A preparação `tentativa_20261215_204737/` foi recusada antes de movimento porque a parada estava liberada. Foi encerrada. A janela experimental passou a ignorar `r` antes da confirmação no chat; a função de parar permanece disponível, e o bloqueio é restaurado quando o executor termina. O programa instalado de parada não foi modificado.
- A preparação final está em `tentativa_20261215_204950/`.
- **Última posição pelo AMCL no mapa: x=−0,20 m, y=−0,30 m, orientação=−2,7°, incerteza de posição=0,18 m.** A busca pelo LiDAR obteve nota 0,98 e 99% dos pontos a até 15 cm das paredes. Uma alternativa tinha nota inferior, 0,69, e não impediu a inicialização.
- As duas verificações estacionárias passaram. Na segunda: LiDAR 7,6 Hz, IMU 20,1 Hz, rodas 20,0 Hz, odometria 11,6 Hz; corredor frontal livre por 3,52 m; parada bloqueada e comandos zero.
- Os sete nós Nav2 permaneceram ativos durante os 30 s da observação. Não apareceu `CRITICAL FAILURE` no log dessa tentativa.
- O executor recusou a partida ao consultar a transformação `map` → `base_footprint`: `tf2.ConnectivityException`, árvores TF sem conexão no buffer desse executor. A causa da indisponibilidade não foi fechada. Não houve envio do destino de navegação nem solicitação de `r` nesta última preparação, pois a verificação falhou antes da pergunta de prontidão.
- A gravação `real_bag_1797378805/` confirma **974 comandos, todos zero**, último comando zero e 648 amostras de odometria com **0,00 m de deslocamento**. O intervalo máximo da IMU foi 0,181 s nessa gravação.
- **Testes encerrados conforme solicitado:** bringup, localização, Nav2, gravação e janela de parada fechados; nenhum processo destes testes permaneceu na consulta final. O arquivo de habilitação da liberação foi removido (`RELEASE_BLOCKED`). Logs e gravações foram copiados para o PC.

A execução final de navegação não chegou a mover o robô devido à falha de TF. Não foram iniciadas novas tentativas após esse encerramento.

## Repetição anterior — confirmação do operador e movimento de 33 cm

**O robô percorreu 0,33 m e parou automaticamente por falta de dados da IMU. Não completou o destino de 1 m.**

O usuário pediu que fosse consultado antes de pressionar `r`. O executor passou a aguardar uma confirmação explícita no chat, além da liberação pelo teclado. Foram realizadas duas preparações adicionais:

1. `tentativa_20261215_203133/`: os sensores passaram nas verificações estacionárias e os sete nós Nav2 permaneceram ativos por 30 s. Após a confirmação do usuário, um novo processo do executor não recebeu IMU, estados das rodas e odometria durante sua espera inicial de 4 s; recusou o movimento. A gravação, porém, recebeu os três tópicos continuamente, com intervalos máximos de 0,158 s na IMU/rodas e 0,252 s na odometria. Isso distingue a falta de recepção naquele executor de uma interrupção da publicação dos sensores. Todos os 1.669 comandos ao controlador foram zero; não houve deslocamento.
2. `tentativa_20261215_203925/`: o executor definitivo passou a descobrir os sensores e planejar antes da pergunta de prontidão, mantendo o mesmo processo durante a espera pela confirmação. A descoberta inicial permite até 30 s, exigindo dados recentes; os limites de interrupção durante movimento foram preservados. Os sete nós Nav2 passaram novamente pela observação de 30 s. A rota de 1,02 m teve desvio lateral planejado máximo de 4 cm. O usuário foi consultado novamente e confirmou estar pronto. O executor recebeu a liberação pelo teclado e aguardou 3 s antes de enviar o destino.

### Movimento e parada automática

- Resultado do executor: `IMU sem dados`, após aproximadamente 2,8 s de execução.
- Deslocamento final na odometria: **0,3303 m**; erro restante pelo AMCL: 67 cm.
- Desvio lateral máximo informado: aproximadamente 1 cm; giro final: −5,7°.
- Variação dos dois encoders: aproximadamente −9,9 rad em cada roda.
- O log do `MPU6050Hardware` registra falta de amostra I²C nova em `0x68` às `1797378268.862928403`, suprimindo a publicação. Às `1797378269.412910629`, registra retorno das leituras.
- O `yaw_hold` registrou `Moving without yaw correction: no_imu` durante a interrupção.
- A gravação mediu intervalo máximo de **0,604 s** entre mensagens da IMU, enquanto os estados das rodas tiveram intervalo máximo de 0,206 s.
- Foram registrados 408 comandos ao controlador, dos quais 54 não zero; módulo máximo de velocidade linear: 0,12 m/s. O **último comando foi zero**, tanto linear quanto angular.
- Bringup, localização, Nav2, gravação e janela de parada desta repetição foram encerrados. A consulta de processos não encontrou os nós físicos/nav ativos após o encerramento.

**Próximo passo atual:** investigar a interrupção I²C da IMU durante movimento antes de outra partida. A inspeção dos conectores informada pelo usuário não eliminou a falha. A perda anterior de heartbeat não se repetiu nas duas observações de estabilidade de 30 s, mas sua causa continua sem diagnóstico fechado.

Os logs e rosbag das duas repetições foram copiados para este PC. `real_bag_summary.json` contém métricas das três gravações reais e os intervalos por tópico. O histórico abaixo descreve o primeiro ensaio.

## Preparação

- O `git pull --ff-only origin improve-speed-control` atualizou a branch local `codex/robot-platform-abstraction` de `4185e03` para `bae02bf`.
- Foram lidos os relatórios de mapeamento/navegação de 15/12 e calibração de 14/12, encontrados no cartão do robô.
- A pasta `calib_pi/mapeamento_2026-12-15/` foi copiada para este PC: 74 arquivos, 125.382.033 bytes. O SCP terminou com sucesso.
- O usuário informou que as ligações da IMU e do encoder direito foram revisadas, e confirmou espaço livre e uma pessoa disponível na parada pelo teclado para o teste de 1 m.
- Simulação: `ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=92`. Hardware: domínio `77`, também restrito a localhost. Nenhum nó de controle físico foi iniciado durante a simulação.

## Comparação simulada

Uma execução por variante, com o robô falso e o mapa `mapa_volta3_5cm.yaml` do relatório. Posição inicial conhecida do simulador: `(0,25, -0,44, -0,066 rad)`. Destino: 1 m à frente física, que corresponde a `linear.x` negativo.

Todas as variantes usam tolerância de posição de 15 cm e inflação de 25 cm, conforme as propostas pendentes do relatório. A configuração original versionada usa 12 cm e 35 cm, respectivamente.

| Variante | Alteração adicional | Resultado | Distância na odometria | Erro final AMCL | Desvio lateral máximo |
|---|---|---|---|---|---|
| T1 | Retira `GoalAlign` | Chegou, status 4 | 0,93 m | 13 cm | 4 cm |
| T2 | Pontos de alinhamento em -0,3 m | Abortou, status 6 | 0,68 m | 36 cm | 3 cm |
| T3 | T2, horizonte 2,5 s e giro máximo 0,25 rad/s | Abortou, status 6 | 0,72 m | 30 cm | 3 cm |

T1 é a candidata ao primeiro teste físico. Uma única execução em um modelo cinemático ideal não valida desempenho repetido nem as limitações de torque e os sensores do robô real. Houve mensagens de descarte de leituras por atraso em TF. Os resultados completos estão em `results.json` e nos logs por variante.

O primeiro preparo simulado foi interrompido durante a busca global da posição. A comparação passou a usar a posição verdadeira do robô falso. Um segundo preparo excedeu o tempo de espera pela parada virtual; o executor foi ajustado para só enviar a tecla após a mensagem `PARADO`, e então a comparação acima foi concluída.

## Verificação estacionária do hardware

Antes de qualquer movimento, o primeiro período de observação de 10 s passou:

- `imu_broadcaster`, `joint_broadcaster` e `diff_controller` ativos.
- LiDAR: 5,9 Hz, maior intervalo de 0,260 s.
- IMU: 17,6 Hz, maior intervalo de 0,054 s.
- Odometria: 12,0 Hz, maior intervalo de 0,089 s.
- Estados das rodas: 17,6 Hz, nomes das duas rodas presentes. Esta observação estacionária não verifica contagem durante movimento.
- Parada pelo teclado bloqueada, comando zero chegando ao controlador.
- Corredor frontal de 40 cm de largura: 3,83 m livres pelo LiDAR.
- Bias medido em repouso: x=0,00016, y=0,00136, z=-0,00251 rad/s.

## Tentativa de teste físico

- A busca global encontrou posição única: x=0,11 m, y=-0,31 m, rumo=3,0°, nota 0,99; 99% dos pontos ficaram a até 15 cm das paredes. O AMCL inicializou em x=0,10 m, y=-0,30 m, rumo=3,5°, com incerteza informada de 0,19 m.
- A segunda observação estacionária também passou: LiDAR 7,8 Hz, IMU 18,4 Hz, odometria 12,0 Hz, estados das rodas 18,4 Hz; parada bloqueada, comandos zero e 3,83 m livres à frente.
- A consulta inicial encontrou rota de 1,03 m até um destino 1 m à frente, com desvio lateral máximo de 6 cm.
- Antes de executar o movimento, a segunda consulta retornou **`SEM ROTA`**. Nenhum destino de navegação foi enviado após essa recusa.
- O log do gerenciador de ciclo de vida identifica **perda do heartbeat do `waypoint_follower` por 4.000 ms**, seguida da desativação dos nós relacionados. Isso ocorreu antes do `SEM ROTA`. A causa da perda do heartbeat ainda não foi determinada; não há evidência suficiente para atribuí-la ao hardware, à carga ou ao DDS.
- A gravação confirma **612 comandos recebidos pelo controlador, todos zero**, e **486 amostras de odometria com deslocamento final de 0,00 m**. Ver `real_bag_summary.json` e a pasta `real_bag_1797377159/`.

**Resultado físico: bloqueado antes do movimento.** O teste real de chegada ainda não foi realizado.

## Estado ao encerrar o primeiro ensaio

Bringup, localização, navegação, gravação e parada interativa desta sessão foram encerrados. A consulta de processos não encontrou `ros2_control_node`, `rplidar_node`, `bt_navigator`, gerenciadores de ciclo de vida ou `parada_teclado` ativos. Os arquivos versionados do código de controle não foram alterados nesta sessão; configurações e executores experimentais estão nesta pasta não versionada.

Naquele momento, o próximo trabalho era reproduzir a perda de heartbeat com o robô parado e conferir a estabilidade do ciclo de vida antes de repetir o destino real de 1 m. A atualização no início deste documento registra as repetições e a falha de IMU observada durante o primeiro movimento. A T1 ainda não completou um destino físico.

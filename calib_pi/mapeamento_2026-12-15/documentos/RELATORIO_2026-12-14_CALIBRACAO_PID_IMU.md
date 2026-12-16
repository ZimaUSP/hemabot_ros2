# Relatório — 14/12/2026: calibração do PI das rodas e correção de rumo pela IMU

Robô: **Hema na Raspberry `192.168.1.156`**, branch `improve-speed-control` (último commit `44cef1d Calibração PI IMU`).
Todos os testes foram feitos nesse robô. Os dados brutos estão em [`dados_2026-12-14/`](dados_2026-12-14/).

## Resumo

| Item | Antes | Depois | Situação |
|---|---|---|---|
| PI das rodas (`speed_kp` / `speed_ki`) | 0,001 / 0,0175: rodas a 43–103 % da referência | **0,02 / 0,10**: 88–114 % | Quase calibrado (meta ±10 %) |
| Raio das rodas (`wheel_radius`) | 0,040 m: odometria ~25 % maior que a real | **0,0332 m** (Ø 66,3 mm): erro de 1 % | Calibrado |
| Correção de rumo pela IMU | P sobre a taxa de giro, ganho 0,2: sem efeito | **kp 1,0 + ki 1,0 sobre o rumo, limite 0,25**: desvio médio 31,5 cm → 8,0 cm em 2,4 m | Funciona; falta resolver um desvio residual para a direita |
| Correção de rumo no uso normal | Só em script de teste | **Nó `yaw_hold` no bringup** (joystick e Nav2 passam por ele) | Feito; aceitação em 3 de 5 passadas |
| Curvas | Giro real a 30–40 % do pedido | Sem mudança | Limite de hardware (torque e alimentação) |

**Nada disso está commitado.** As alterações estão no robô .156. Há um patch em [`dados_2026-12-14/alteracoes_robo156_nao_commitadas.patch`](dados_2026-12-14/alteracoes_robo156_nao_commitadas.patch).

---

## 1. Contexto descoberto no dia

- **Existem duas Raspberries clonadas do mesmo cartão**: `192.168.1.156` (também .245) e `192.168.1.155` (também .77). As duas têm o mesmo hostname `hemabot`, a mesma chave de host SSH e o mesmo `machine-id`, então o SSH não diferencia uma da outra. **O Hema é a .156.** Antes de agir, confirme com `hostname -I` em qual placa você está.
- Na .155, a pedido, troquei a branch de `mapeamento` para `improve-speed-control`, mas **não compilei**. O serviço `hemabot-ros` dela continua rodando o build antigo, da `mapeamento`. Por isso o código-fonte e o build da .155 não batem (ver pendências).
- No .156, a **frente física do robô é `linear.x` negativo**.
- No .156, `left_wheel_joint` é a roda **esquerda física**: confirmado girando a roda à mão. Isso contradiz a anotação de 08/12, que valia para outra configuração.
- A IMU (MPU6050, `0x68`) funciona no .156 e não responde na .155.
- O PID com IMU que o usuário estava testando só existia em alterações não commitadas no .156. O usuário deu push delas durante o dia (`44cef1d`).

## 2. O que foi feito, em ordem

### 2.1 Teste de degrau com o robô suspenso: abortado
- Degrau de 3,8 rad/s com o robô suspenso. A roda esquerda disparou para 13,9 rad/s com 56 % de duty, e o teste abortou sozinho.
- **Causa:** o feedforward foi calibrado no chão, e o PI estava praticamente desligado. Sem carga, o mesmo duty gira muito mais rápido.
- **Conclusão:** ensaios com o robô suspenso não servem para este robô.

### 2.2 Correção de rumo original (P, ganho 0,2): sem efeito
- A/B no chão, para a frente: reta de 6 s → +8,4° sem correção e +2,4° com correção.
- Na reta, a correção ficou em ±0,012 rad/s, pequena demais para ter efeito. A diferença entre as passadas era variação natural.

### 2.3 Versão "forte" da correção (kp 1,0, ki 1,0 sobre o rumo, limite 0,15)
- Foi acrescentado um termo integral sobre o erro de rumo, ativo só quando o comando é ir reto.
- 6 passadas intercaladas, reta de 6 s:

| | Passada 1 | Passada 2 | Passada 3 | Média |
|---|---|---|---|---|
| Sem correção | +6,6° | +9,8° | +2,8° | 6,4° |
| Com correção | +0,1° | +4,6° | +2,6° | 2,4° |

- Nas curvas (pedido de ±0,3 rad/s), o giro real ficou entre 0,04 e 0,11 rad/s, com ou sem correção. **O gargalo eram as rodas.**

### 2.4 Ajuste do PI das rodas
- O `motor_test --calibrate`, o fluxo automático do Luka, **não funciona neste robô**:
  - **Suspenso:** a roda já gira a 11–12 rad/s com 35 % de duty e satura em ~15 rad/s.
  - **No chão:** uma roda sozinha não consegue girar o robô (0–2 rad/s com até 70 %).
  - Nos dois casos o script não encontra transientes para analisar.
- O ajuste foi feito à mão, em malha fechada, no chão: degraus de frente e ré a 3,8 e a 2,5 rad/s. Os valores são a velocidade em regime como % da referência (roda esquerda / roda direita):

| Rodada | kp / ki | 3,8 frente | 3,8 ré | 2,5 frente | 2,5 ré | Observação |
|---|---|---|---|---|---|---|
| r0 | 0,001 / 0,0175 (antigo) | 89 / 90 | 77 / 79 | 97 / 103 | 43 / 72 | Fica abaixo da referência |
| r1 | **0,02 / 0,10** | 97 / 88 | 104 / 99 | 96 / 110 | 84 / 91 | |
| r1b | **0,02 / 0,10** (repetição) | 97 / 97 | 109 / 110 | 105 / 103 | 106 / 114 | Confirma a r1 |
| r15 | 0,03 / 0,15 | 96 / 102 | 92 / 100 | 50 / 51 | 49 / 62 | Trava a 2,5 rad/s |
| r2 | 0,05 / 0,20 | 97 / 101 | 97 / 92 | 55 / 87 | 83 / 95 | Começa a oscilar |

- **Escolhido: kp 0,02 / ki 0,10.**
- Com 12 pulsos por volta, a 3,8 rad/s chega um pulso a cada ~140 ms, quase 3 ciclos do controle. Isso limita o quanto os ganhos podem subir sem oscilar.

### 2.5 Correção de rumo levada para `apply_yaw_correction.py`
- Foram acrescentados os argumentos `--kp`, `--ki` e `--limit`. Testado sem ROS: com `ki=0`, kp 0,2 e limite 0,08, o comportamento é idêntico ao do script original.
- Reta de 10 s, com o PI novo:

| | Passada 1 | Passada 2 | Passada 3 | Média |
|---|---|---|---|---|
| Sem correção | +28,1° | +8,3° | +13,8° | 16,7° |
| Com correção (limite 0,15) | +2,5° | +1,2° | +6,6° | 3,4° |

### 2.6 Retas de 20 s com trena: escolha do limite
Lateral medido na trena (E = esquerda, D = direita) / distância ao longo da fita. O raio ainda era o antigo (0,040):

| Modo | Passada 1 | Passada 2 | Pior rumo (IMU) | Correção no limite |
|---|---|---|---|---|
| A, sem correção | 34,2 cm E / 180 cm | 15,3 cm E / 203,7 cm | +39,0° / +13,5° | — |
| B, limite 0,15 | 23,5 cm E / 190,5 cm | 5,6 cm D / 205 cm | +22,7° / −5,9° | 98 e 32 amostras |
| C, limite 0,25 | 5,7 cm E / 196 cm | 7,0 cm D / 205 cm | +8,4° / −4,8° | nunca |

- **Limite 0,25 escolhido.** Com 0,15 a correção satura quando o robô puxa forte.
- O rumo da IMU bateu com a trena com diferença de poucos graus.
- **A odometria superestimava a distância:** a razão trena/odometria ficou entre 0,73 e 0,83.

### 2.7 Raio das rodas
- Diâmetro externo medido, com a borracha: **66,3 mm → `wheel_radius: 0.0332`**. Antes era 0,040, correspondente a 80 mm.
- Validação, reta de 20 s com correção: odometria **2,44 m** contra trena **2,47 m** (razão 1,01), com desvio lateral de 3 cm D.
- Agora 0,12 m/s comandados resultam em **0,123 m/s** reais. Antes resultavam em ~0,095 m/s.
- O `wheel_separation: 0.169` está correto, segundo o usuário.

### 2.8 Nó `yaw_hold` no bringup e teste de aceitação
- Novo nó `minihema_launch/scripts/yaw_hold.py` na cadeia `twist_mux` → `/cmd_vel_mux` → `yaw_hold` → `/diff_controller/cmd_vel_unstamped`. Ele:
  - publica uma saída para cada comando recebido; se os comandos param, o `diff_controller` para o robô pelo próprio timeout;
  - repassa o comando sem correção se a IMU falhar ou se o bias do gyro ainda não tiver sido medido;
  - transforma comandos NaN em zero;
  - re-mede o bias do gyro a cada parada;
  - aceita trocar `enabled`, `kp`, `ki` e `limit` em tempo real, com `ros2 param set /yaw_hold ...`;
  - publica o diagnóstico em `/yaw_hold/correction`: x = correção aplicada, y = erro de rumo, z = taxa de giro filtrada.
- Launch: `use_yaw_hold`, padrão `True`. Com `use_yaw_hold:=false`, a ligação volta a ser exatamente a antiga.
- Testes sem ROS: 4 de regressão e 10 do núcleo do nó, todos passaram (`dados_2026-12-14/testes_offline/`).
- No robô: ligação dos tópicos, repasse de comando zero e troca de parâmetros em tempo real conferidos.
- **Aceitação**, reta de 20 s (~2,4 m) com comando em `/cmd_vel` (caminho do Nav2), critério de desvio ≤ 10 cm:

| Passada | Trena: lateral | Trena: ao longo | IMU: lateral previsto | Diferença trena − IMU |
|---|---|---|---|---|
| A1, desligado | 44 cm D | 237 cm | 33 cm D | 11 cm |
| C1, ligado | 16 cm D ✗ | 243 cm | 2 cm D | 14 cm |
| C2, ligado | 0,15 cm D ✓ | 242,5 cm | 1 cm D | ~0 |
| A2, desligado | 19 cm D | 243 cm | 18 cm D | 1 cm |
| C3, ligado | 11 cm D ✗ | 242,5 cm | 3 cm D | 8 cm |
| C4, ligado | 6 cm D ✓ | 245 cm | 4 cm D | 2 cm |
| C5, ligado | 6,6 cm D ✓ | 243 cm | 0 cm | 6,6 cm |

- Média: **sem correção 31,5 cm, com correção 8,0 cm** (−75 %). Pelo critério, **3 de 5 aprovadas**, então a aceitação ainda não passou.
- Pela IMU, as 5 passadas com correção foram retas, com desvio previsto ≤ 4 cm. **O nó faz o trabalho dele.** O que sobra é um **desvio sistemático para a direita**, de 0 a 14 cm, que a IMU não enxerga.

## 3. Alterações no robô .156 (não commitadas)

| Arquivo | Mudança |
|---|---|
| `src/d_hospital_description/urdf/ros2_control.xacro` | `speed_kp` 0,02 e `speed_ki` 0,10. O original está em `calib_pi/ros2_control.xacro.orig`. |
| `src/minihema_launch/config/controllers.yaml` | `wheel_radius: 0.0332` |
| `src/d_hospital_description/config/controllers.yaml` | `wheel_radius: 0.0332`, igual ao de cima |
| `src/minihema_launch/scripts/observe_yaw_correction.py` | Termo integral sobre o rumo (`ki`, desligado por padrão) e `track_bias` |
| `src/minihema_launch/scripts/apply_yaw_correction.py` | `--kp`, `--ki`, `--limit`; padrões 1,0 / 1,0 / 0,25 |
| `src/minihema_launch/scripts/yaw_hold.py` (**novo**) | Nó de manutenção de rumo |
| `src/minihema_launch/launch/minihema_launch.py` | Argumento `use_yaw_hold` e nó `yaw_hold` |
| `src/minihema_launch/CMakeLists.txt` e `package.xml` | Instalação do nó e `exec_depend` de `rcl_interfaces` |
| `calib_pi/` (não versionada) | Dados, logs e scripts do ajuste do PI, e cópia dos dados de `/tmp` |

O `minihema_launch` foi compilado **sem** `--symlink-install`, como estava antes. Os scripts ficam no `install/` como cópias, então qualquer mudança neles exige `colcon build --packages-select minihema_launch`.

## 4. Dados guardados

Em `docs_local/dados_2026-12-14/`, no PC:

| Pasta / arquivo | Conteúdo |
|---|---|
| `robo_tmp_claude_guinada/` | Tudo de `/tmp/claude_guinada` do robô: CSVs e logs de todas as passadas de rumo (`A_`/`B_`, `forte_*`, `final_*`, `reta20_*` com `_odom.csv`, `bringup_*`), e as tentativas descartadas em `descartadas/` |
| `robo_tmp_claude_teste1/` | Teste de degrau suspenso (abortado) |
| `robo_calib_pi/` | Coletas do `motor_test` (`encoders_pi_*`, `encoders_chao_*`), rodadas do PI (`chao_r*.csv`), logs dos launches, `rodada_pi.sh`, `ros2_control.xacro.orig` |
| `robo_testes_guinada_manha/` | Testes A/B da manhã, feitos pelo usuário (`guinada_ab_*`, `guinada_ativa_*`) |
| `scripts_claude/` | Scripts usados nos testes: perfis, resumos, passadas, gravação de odometria, versão forte |
| `testes_offline/` | Testes sem ROS (`cmp.py`, `test_yaw_hold.py`) e análises |
| `alteracoes_robo156_nao_commitadas.patch` | `git diff` do robô no fim do dia, sobre `44cef1d` |
| `yaw_hold.py` | Cópia do nó novo, que não aparece no patch por ser arquivo novo |

No robô, `/tmp/claude_guinada` e `/tmp/claude_teste1` também foram copiados para `~/hemabot_ros2/calib_pi/tmp_claude_*`, que sobrevive ao reboot.

## 5. Quando o PID pode ser considerado calibrado

| Laço | Critério | Situação |
|---|---|---|
| PI das rodas | No chão, entre 2 e 5 rad/s, nos dois sentidos: regime a ±10 % da referência, 90 % da referência em menos de 0,5 s, sem oscilação, em 3 repetições | **Quase**: 88–114 %; algumas fases levam até 2 s para chegar a 90 %; abaixo de 2,5 rad/s não foi testado |
| Manutenção de rumo | Reta de 2,4 m pelo bringup, desvio lateral ≤ 10 cm em 5 de 5 passadas, medido na trena | **3 de 5.** Pela IMU, 5 de 5. Falta resolver o desvio residual para a direita. |
| Curvas e giro no lugar | Giro real a ±20 % do comandado | **Não.** Fica em 30–40 %, por limite de torque e alimentação, não de ganho. |

## 6. Pendências e cuidados

1. **Commitar as alterações do .156** (seção 3). Por enquanto elas só existem naquele cartão.
2. **Placa .155:** voltar para a `mapeamento` (`git checkout mapeamento`) ou compilar a `improve-speed-control`. Do jeito que está, o código-fonte e o build não batem.
3. **Nav2:** o termo integral só age quando o giro comandado é menor que 0,03 rad/s. Na primeira navegação, observe o comportamento. Se atrapalhar, desligue em tempo real com `ros2 param set /yaw_hold enabled false`.
4. **Curvas:** o robô entrega só 30–40 % do giro pedido. Antes de mexer em ganhos, verifique a alimentação dos motores. Em 10/12 o L298N recebia só ~6,2 V. Considere também um driver MOSFET, como TB6612FNG ou DRV8833.
5. **PI das rodas:** falta um degrau abaixo de 2,5 rad/s, região perto da zona morta, que é o que a roda de dentro usa nas curvas.
6. O bringup subido durante os testes foi derrubado no fim. Para usar o robô, suba de novo com `ros2 launch minihema_launch minihema_launch.py` ou com o serviço.

---

## ▶ PRÓXIMO PASSO A EXECUTAR

**Descobrir a causa do desvio residual para a direita**, de 0 a 14 cm, que a IMU não enxerga e que impediu a aceitação (3 de 5).

**Pré-requisito:** commitar as alterações da seção 3.

**Procedimento** (cerca de 15 min, robô no chão, ~3 m livres à frente):

1. No .156, suba o bringup: `ros2 launch minihema_launch minihema_launch.py`. O `yaw_hold` sobe ligado, com limite 0,25.
2. Coloque o robô na marca, **alinhado com um esquadro** encostado nas duas rodas e perpendicular à fita. **Antes de partir, empurre o robô ~2 cm para a frente com a mão**, para a roda boba se alinhar.
3. Rode 3 passadas com a correção ligada, uma por vez, reposicionando o robô entre elas:
   `~/hemabot_ros2/calib_pi/tmp_claude_guinada/passada_bringup.sh C <n>`
   O script liga o `yaw_hold`, faz 3 s parado e 20 s em linha reta pelo `/cmd_vel`, e imprime o rumo e o desvio lateral previstos pela IMU. O CSV fica na mesma pasta. Uma cópia do script está em `dados_2026-12-14/scripts_claude/`.
4. No fim de cada passada, meça com a trena a distância até a fita **na frente e na traseira** do robô, além da distância ao longo da fita.

**Como interpretar:**

| Resultado na trena | Causa | O que fazer |
|---|---|---|
| Frente e traseira à mesma distância da fita (robô **paralelo**, só deslocado) | Alinhamento na partida ou roda boba empurrando de lado | Gabarito de partida, ou pré-orientar a roda boba no próprio software (um pequeno avanço antes do teste). Repetir a aceitação. |
| Frente mais à direita que a traseira (robô **apontando para a direita**, ~2–3°) | Bias do gyro diferente com os motores ligados (vibração ou campo magnético) | Medir o gyro com os motores girando e o robô parado (rodas suspensas) e comparar com o bias em repouso. Se diferir, compensar no `yaw_hold` ou afastar a IMU dos motores. Repetir a aceitação. |

Depois disso, repita o **teste de aceitação**: 5 passadas com a correção ligada, critério ≤ 10 cm em todas.

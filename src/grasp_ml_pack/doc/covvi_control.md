# Controle da mão COVVI — melhorias

Estado na célula da esteira: `grasp_executor` fecha os cinco dedos de uma vez
por `FollowJointTrajectory` no `hand_position_controller` (mão em `effort` +
PID). Cada falange para no objeto, e o atraso dela em relação ao comando diz que
houve contato. A pega está em [`estrategia_de_pega.md`](estrategia_de_pega.md).
Real: `SetCurrentGrip` (grip de fábrica) ou `SetDigitPosn` (posição por dedo).

## Pegar objetos no Gazebo

Só a célula da esteira pega objetos: mão em `effort` + PID, braço em velocidade e
colisões que seguem as malhas. Ver [`estrategia_de_pega.md`](estrategia_de_pega.md).

Na célula tátil (`end_effector:=hand`) a mão **não segura por atrito**. As 32
juntas dela são de posição (`hand_pack/config/cr10_covvi_controllers.yaml`): o
Gazebo põe o dedo no ângulo pedido, sem força, e ele empurra ou atravessa o
objeto.

### Plugin de mimic (tentativa removida)

O pacote `gazebo_mimic_plugin`, as funções `strip_mimic_joints_from_ros2_control` e
`inject_mimic_joint_plugins` (`hand_pack/urdf_helpers.py`) e o arquivo
`touch_pack/config/tactile_hand_controllers.yaml` faziam as falanges seguirem o
dedo com força. Nenhum launch os usava: com os valores da época o modelo inteiro
diverge. Saíram do projeto em 25/12/2026 e continuam no git, no commit `08aa7ac`.

A causa é o amortecimento e o ganho D, explícitos, com o passo de 4 ms do
`research_lab.world`. Medido em 24/12/2026, com o braço e os 6 drivers presos:

| p | d | damping das mimic | friction | Maior erro da falange |
|---|---|---|---|---|
| 3 | 0 | 30 | 10 | diverge |
| 3 | 0 | 0,03 | 0 | diverge |
| 3 | 0 | **0,01** | **0** | 0,0055 rad |
| 3 | 0 | 0,002 | 0 | 0,0051 rad |
| 3 | 0,03 | 0,002 | 0 | 0,28 rad |
| 40 | 0,2 | 0,002 | 0 | 0,56 rad |

Para retomar: p = 3, d = 0, damping ≤ 0,01 e friction 0 nas juntas mimic. Falta
testar a pega, e publicar as 26 juntas mimic por outro caminho, porque elas saem
do `/joint_states`.

### Fallback — attach cinemático (mantido, DESLIGADO por default)

O nó **`kinematic_attacher`** (`touch_pack`, console_script) continua no
pacote para demos de pick-and-place em que a força de preensão **não** é o
objeto de estudo — cola `pick_object` a `::hand_base_link` via
`/gazebo/set_entity_state`. `tactile_cell.launch.py` **não** o sobe mais.
Para usar:
```
# O mundo da célula tátil não tem objeto: coloque antes um modelo `pick_object`.
ros2 run touch_pack kinematic_attacher
ros2 service call /kinematic_attach/attach std_srvs/srv/Trigger   # feche a mão antes
ros2 service call /kinematic_attach/detach std_srvs/srv/Trigger   # solta
```
O `grasp_executor` (conveyor cell) **não** usa mais attach: a mão da
célula roda em `effort` + PID (`config/cell_controllers.yaml`) e o objeto
sobe só pelo atrito do aperto.

## Aplicado nesta rodada (aditivo, sem tocar no caminho de comando)

| item | o quê | arquivos |
|---|---|---|
| P0 #3, #4 | Nó **`grasp_sense`** (só leitura da COVVI): `DigitTouchAllMsg` + `DigitStatusAllMsg` → `/grasp/holding`, `/grasp/slip`, `/grasp/contact_count`, `/grasp/fault`. O `grasp_executor` consome: **gate de fault antes de fechar**, **confirmação de posse após o lift** (holding=False → nova tentativa, depois falha) e **de novo antes de soltar na caixa** (holding=False → falha). Sem o nó no ar, vale só o caminho do braço. | novo `grasp_sense.py`, `grasp_executor.py`, `setup.py` |
| P1 #5 | `hand_ik(grasp_type, obj_diameter, primitive=None)` — com `primitive` (`cylinder`/`box`/`sphere`, vindo do `object_detector`) o fechamento vira **diferencial por dedo** (envolver × opor). `primitive=None` = comportamento anterior, sem regressão. | `kinematics.py` |

`grasp_sense` params: `eci_prefix` (`/covvi/hand`), `touch_on` (12/255),
`min_digits` (2), `slip_window_s` (0.4). Suba-o no launch ao lado do
`grasp_executor` quando o ECI estiver ativo.

## A fazer com a mão real na frente (precisa de calibração/hardware)

### P0 #1 — fechar pelo tátil, não pelo lag
Hoje os cinco dedos recebem o alvo fechado de uma vez, e cada um para no objeto
pelo limite de força do firmware. O sinal direto de contato é
`DigitStatusAllMsg.{dedo}_touch` / `_stall` e `DigitTouchAllMsg.{dedo}_touch`
(0–255). Para objetos frágeis, parar cada dedo quando `status.{d}_touch or
touch_val[d] >= touch_on`. O `grasp_sense` já assina os dois streams; falta
comandar os dedos um a um em `GraspExecutorNode._close`.

### P0 #2 — setpoint de força de preensão por dedo
Depois do contato, um P pequeno por dedo mantendo `DigitTouch[d]` num alvo
leve (ex. 30–60/255), com `MotorCurrentAllMsg` como teto duro (abort/relaxa se
a corrente de qualquer dedo passar de X). **Precisa da relação tátil→força**
(0–255 não tem mapa em Newton documentado): meça pressionando cada dedo contra
uma balança/célula em algumas posições e ajuste uma reta. Ganho conservador,
saída de `SetDigitPosn` limitada a poucos passos por ciclo.

### P1 #6 — usar os 14 grips de fábrica
`SetCurrentGrip(grip_id)` roda o fechamento proporcional do firmware (com
tratamento de corrente/contato próprio) — melhor para a mão real que
`SetDigitPosn` cru. Tabela `objeto/tipo → CurrentGripID` (os IDs 1–14 já estão
listados em `palpation_gui.py`), com `SetDigitPosn` só no ajuste fino. Para o
sim, mapear cada `CurrentGripID` a um preshape em `HAND_CONFIGS`. Testar cada
grip uma vez na mão real e anotar o preshape resultante de `DigitPosnAllMsg`.

### P2 #8 — caminho de servo a 50–100 Hz
`SetDigitPosn` está com debounce de 60 ms (~16 Hz) — serve para preshape, não
para o servo de força do P0 #2. Usar o stream `SetRealtimeCfg` (que a GUI já
liga) para os dígitos que estão regulando.

### P2 #9 — fidelidade dos mimics do twin
Os 25 mimics seguem os 6 drivers por razão constante. Os dedos reais são
4-barras: razão distal/proximal não-linear, back-drive no contato. Varrer cada
driver 0→máx na mão real, gravar `DigitPosnAllMsg`, ajustar as razões (ou um
polinômio de grau 2) por dedo, e reportar o RMSE de ângulo sim×real.

### P2 #10 — `hand_position_controller`
`open_loop_control: true` + `goal_time: 0.0` no `cr10_covvi_controllers.yaml`.
Ok no sim; se o mirror da mão real algum dia passar por esse controlador ele
não rastreia (sem correção por feedback). Verificar o caminho do mirror; se
for por ele, `open_loop_control: false` + afinar os ganhos/effort.

# Estratégia de pega: frasco, tubo e ampola

Uma pega só serve aos três objetos. O código está em `grasp_strategy.py` (onde
e como pegar) e `grasp_executor.py` (movimento e conferências). Os testes estão
em `test/`.

## A pega

A palma fica na vertical, com o polegar para **baixo** e já em oposição
(Rotate = 1). Os dedos apontam para fora da base do robô, 12° abaixo da
horizontal.

| Fase | O que acontece |
|---|---|
| `APPROACH` | Abre a mão e vai para 17 cm acima da pega, por um caminho conferido contra a célula. |
| `DESCEND` | Desce na vertical. O objeto entra pela boca da mão, entre polegar e dedos, sem encostar. |
| `ENGAGE` | Anda de lado até o objeto ficar junto da palma. |
| `GRASPING` | Fecha os cinco dedos. Cada falange para no objeto, com força limitada. |
| `LIFTING` | Sobe 17 cm e confere se o objeto veio junto. |
| `TRANSIT` | Leva até acima da caixa, com a mão 2 cm acima da borda. |
| `PLACING` | Solta e confere se o objeto caiu dentro da caixa. |
| `HOMING` | Volta à HOME. |

A mão passa a 8 mm da esteira. Estação, caixas e HOME são a mesma postura do
braço com a junta 1 girada, por isso o caminho não tem troca de ramo.

Os únicos números por objeto são os pontos `MOUTH` e `GRASP`: onde o eixo do
objeto cruza a mão ao descer e ao fechar.

## Por que nada era pego

1. **A colisão da mão não era a mão.** Uma caixa invisível cobria a palma
   (superfície a 39 mm da malha) e as falanges tinham caixas infladas (7 a
   12 mm). O objeto não cabia onde a malha mostrava espaço. Agora são 18 caixas
   a 2–4 mm da malha (`hand_colliders.py`).
2. **O braço era teleportado.** Com interface de posição, o Gazebo põe o elo no
   lugar a cada passo, com velocidade zero. O atrito não arrasta o objeto: a mão
   sobe e ele fica. O braço agora é comandado por velocidade.
3. **O que tocava o objeto não tinha o atrito pedido.** Na conversão de URDF para
   SDF, o Gazebo só aplica `mu`, `kp` e `kd` a uma colisão cujo **nome** contém
   `<elo>_collision`. As caixas infladas, por fora das outras, se chamavam
   `skin` e ficavam sem nada disso.
4. **A HOME antiga encostava na parede.** Em `[0, 0, 90, -90, -90, 0]` a mão
   aberta entra 31 mm na `wall_left`. No Gazebo as juntas paravam a até 0,55°
   do alvo; em lugar livre o erro é menor que 0,05°.
5. **Os dedos vibravam.** As falanges tinham inércia de 1e-5 kg·m². Apertando o
   objeto, tremiam até sacudir o braço, e a trajetória nunca terminava.

O detector também tomava a caixa verde pela ampola, e o ciclo terminava em
"sucesso" sem nada na mão.

## Quando algo dá errado

| Situação | O que o executor faz |
|---|---|
| Estação vazia, ou objeto diferente do pedido | Recusa na hora e diz por quê. |
| Nenhum dedo encostou, ou o objeto escapou ao subir | Abre, sai pelo mesmo caminho e tenta mais uma vez, onde o objeto está agora. |
| Falhou duas vezes | `FALHA:<motivo>`, abre a mão e volta à HOME. |
| Objeto tombado | Não tenta. Pede para recolocá-lo na esteira. |
| `/cell/stop`, E-STOP ou Abortar do painel | Para no lugar com o objeto na mão. `Entregar` continua dali. |
| Outro programa moveu o braço, ou algo o segura | Para no lugar. Não abre a mão nem volta à HOME. |

Uma parada encerra a fila do modo autônomo. Uma pega que falha não: o objeto sai
da esteira e a fila segue.

## Ensaios

Todos na célula completa do Gazebo, em 25/12/2026. Fora o `test_9cycles.py`, que
usa a conferência do próprio executor, um programa à parte conferiu cada entrega
pela posição do objeto.

| Ensaio | Frasco | Tubo | Ampola |
|---|---|---|---|
| Três células, seis ciclos por objeto | 6/6 | 6/6 | 6/6 |
| `test_9cycles.py` | 3/3 | 3/3 | 3/3 |
| Só a câmera localiza o objeto, a até 40 mm do centro | 4/4 | 4/4 | 4/4 |
| Modo autônomo | 1/1 | 1/1 | 1/1 |
| Pelos botões do `manual_control` | 1/1 | 1/1 | 1/1 |

Foram 45 pegas em 45, todas na primeira tentativa. O ciclo leva de 12 a 13 s, e
o objeto escorrega no máximo 1,3 mm na mão durante o transporte.

Também passaram, com os três objetos:

- Parada no transporte: o braço anda menos de 0,2° depois do pedido, o objeto
  continua na mão e a entrega segue dali.
- Passo a passo: espera antes de cada fase.
- Objeto que muda de lugar durante a descida, para (0,80; 0,10): a primeira
  tentativa fecha no vazio e a segunda o pega.
- Outro programa que assume o braço no transporte: o executor para, sem soltar o
  objeto.

## Limites

- **Só foi testada em simulação.** O modelo de contato do Gazebo não é a mão
  real. Os pontos `MOUTH` e `GRASP` precisam ser conferidos na bancada, com o
  braço devagar e no passo a passo.
- Os objetos são cilindros em pé. Pelo cálculo há caminho livre em toda a largura
  da esteira até x = 1,20 m; no Gazebo só foram testados os lugares da tabela.
- Com `sim_only:=false` a posição vem só da câmera, e o detector HSV espera as
  cores do Gazebo. Objetos reais pedem o YOLO treinado.
- Na mão real, quem confirma a pega é o `grasp_sense` (contato em pelo menos
  dois dedos). Sem ele no ar, vale só o caminho do braço.

## Repetir os ensaios

```bash
# testes sem Gazebo (~1 min)
cd src/grasp_ml_pack && python3 -m pytest test

# nove ciclos, três por objeto
ros2 launch grasp_ml_pack conveyor_cell.launch.py no_gui:=true
python3 src/grasp_ml_pack/scripts/test_9cycles.py      # em outro terminal
```

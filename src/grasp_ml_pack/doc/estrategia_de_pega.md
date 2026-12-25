# Estratégia de pega: frasco, tubo e ampola

Cada objeto tem a sua pega, e há um comando só: pegar. A câmera diz qual objeto
está na estação e onde, e o robô usa a pega dele. O código está em
`grasp_strategy.py` (as pegas e os caminhos) e `grasp_executor.py` (movimento e
conferências). Os testes estão em `test/`.

## As três pegas

![Palm grip no frasco, claw grip no tubo e fingertip grip na ampola](../../../images/simulacao/pega_frasco_tubo_ampola.jpg)

| Objeto | Pega | Mão | Como segura |
|---|---|---|---|
| Frasco, Ø50 mm | `palm_grip` | Palma para baixo | Desce por cima, com o frasco sob a palma, e fecha os cinco dedos em volta dele. |
| Tubo, Ø24 mm | `claw_grip` | Palma na vertical, polegar para cima | Desce ao lado do tubo, encosta a palma, fecha o punho e põe o polegar por cima. |
| Ampola, Ø10 mm | `fingertip_grip` | Palma para baixo, dedos 31° abaixo da horizontal | Pinça a ampola entre a ponta do polegar e o indicador. Os outros três dedos ficam abertos. |

As três seguram só por contato e atrito. Os números de cada uma estão em `GRIPS`,
em `grasp_strategy.py`: orientação da mão, dedos abertos, passos do fechamento, e
onde o centro do objeto fica na mão ao fim da descida (`mouth`) e ao fechar
(`grasp`).

A mão passa a 9 mm da esteira no frasco, 8 mm no tubo e 29 mm na ampola. As três
pegas, as caixas e a HOME são a mesma postura do braço com as juntas 1 e 6
giradas, por isso o caminho não tem troca de ramo.

## A câmera decide

- Vale uma imagem tirada **depois** do pedido. A classe define a pega, e a
  posição define aonde a mão vai.
- Na HOME a mão fica fora da imagem. Sobre a esteira ela esconde o objeto, e aí
  vale o que a câmera viu antes. Se aparece outra classe, o executor esquece o
  que sabia, leva o braço à HOME e olha de novo.
- O objeto que está na mão não conta como objeto na estação.
- Ninguém pergunta à esteira o que ela trouxe. A posição que o Gazebo informa só
  serve para conferir se o objeto está em pé, se subiu com a mão e se caiu na
  caixa.

Cada objeto nasce no Gazebo com um nome novo (`pick_object_1`, `pick_object_2`…).
Com o nome do anterior, o desenho do objeto novo às vezes sumia junto com o do
antigo: em 20 de 37 trocas a câmera não o viu em 5 s.

## Fases

| Fase | O que acontece |
|---|---|
| `LOOKING` | Espera a imagem da câmera. |
| `APPROACH` | Abre a mão no formato da pega e vai para 17 cm acima, por um caminho conferido contra a célula. |
| `DESCEND` | Desce na vertical. O objeto entra na mão aberta sem encostar. |
| `ENGAGE` | Só no tubo: anda de lado até ele ficar junto da palma. |
| `GRASPING` | Fecha os dedos da pega. Cada falange para no objeto, com força limitada. |
| `LIFTING` | Sobe 17 cm e confere se o objeto veio junto. |
| `TRANSIT` | Leva até acima da caixa, com a mão 2 cm acima da borda. |
| `PLACING` | Solta e confere se o objeto caiu dentro da caixa. |
| `HOMING` | Volta à HOME. |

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
| A câmera não vê objeto na estação por 1 s, ou não manda imagem por 5 s | Falha e diz por quê, sem sair do lugar. Só se a mão estiver na frente da câmera o braço vai antes à HOME. |
| Já há um objeto na mão | Recusa: é preciso entregar ou abrir a mão antes. |
| Nenhum dedo encostou, ou o objeto escapou ao subir | Abre, sai, vai à HOME para a câmera olhar de novo e tenta mais uma vez. |
| Falhou duas vezes | `FALHA:<motivo>`. No ciclo completo, volta à HOME com a mão aberta. |
| Objeto tombado | Não tenta. Pede para recolocá-lo na esteira. |
| `/cell/stop`, E-STOP ou Abortar do painel | Para no lugar com o objeto na mão. `Entregar` continua dali. |
| Outro programa moveu o braço, ou algo o segura | Para no lugar. Não abre a mão nem volta à HOME. |

Uma parada encerra a fila do modo autônomo. Uma pega que falha não: o objeto sai
da esteira e a fila segue.

## Ensaios

Todos na célula completa do Gazebo, em 25/12/2026, com a câmera decidindo o
objeto e a pega. Fora o `test_9cycles.py`, que usa a conferência do próprio
executor, um programa à parte conferiu cada entrega pela posição do objeto.

| Ensaio | Frasco | Tubo | Ampola |
|---|---|---|---|
| Objeto em lugar sorteado, a até 60 mm do centro em cada direção | 6/6 | 6/6 | 6/6 |
| `test_9cycles.py` | 3/3 | 3/3 | 3/3 |
| Modo autônomo | 1/1 | 1/1 | 1/1 |
| Pelo botão `Pegar` do `manual_control` | 1/1 | 1/1 | 1/1 |

Foram 33 pegas em 33, todas na primeira tentativa. A câmera errou a posição em no
máximo 4,3 mm, e o objeto escorregou no máximo 2,3 mm na mão. O ciclo leva cerca
de 13 s na ampola, 15 s no frasco e 18 s no tubo.

Também passaram:

- Objeto que muda de lugar durante a descida, para (0,82; 0,09): a primeira
  tentativa fecha no vazio, o braço sai, a câmera olha de novo e a segunda o pega
  (tubo e ampola).
- Frasco trocado por tubo com a mão já em cima dele: o robô percebe a troca, sai
  da frente, olha de novo e pega o tubo com a pega do tubo.
- Estação vazia: o pedido falha com o motivo e o braço não se move.
- Parada no transporte: o braço anda 0,1° depois do pedido, o objeto continua na
  mão e a entrega segue dali (tubo).
- Passo a passo: espera antes de cada fase (tubo).
- Outro programa que assume o braço no transporte: o executor para, sem soltar o
  objeto (frasco e ampola).

## Limites

- **Só foi testada em simulação.** O modelo de contato do Gazebo não é a mão
  real. Os pontos `mouth` e `grasp` precisam ser conferidos na bancada, com o
  braço devagar e no passo a passo.
- Na simulação a câmera reconhece o objeto pela cor (HSV). Objetos reais pedem o
  YOLO treinado (`use_yolo:=true`).
- Os objetos são cilindros em pé. Pelo cálculo há caminho livre em toda a largura
  da esteira até x = 1,05 m; no Gazebo só foram testados lugares a até 60 mm do
  centro da estação.
- Na mão real, quem confirma a pega é o `grasp_sense` (contato em pelo menos
  dois dedos, o que a pinça da ampola atende por pouco: polegar e indicador). Sem
  ele no ar, vale só o caminho do braço.

## Repetir os ensaios

```bash
# testes sem Gazebo (~1 min)
cd src/grasp_ml_pack && python3 -m pytest test

# nove ciclos, três por objeto
ros2 launch grasp_ml_pack conveyor_cell.launch.py no_gui:=true
python3 src/grasp_ml_pack/scripts/test_9cycles.py      # em outro terminal
```

# Mão COVVI com capa, luva e dedos táteis: pacote para o Gazebo

Este pacote reproduz no Gazebo a prótese COVVI vestida: luva de malha, capa de borracha, proteções rígidas, central K8, cinco nós, PCBs flexíveis e dez sensores 5×5. O modelo já está pronto em `modelo/`. Os scripts servem para refazer ou mudar a geometria.

**Situação em 26/12/2026:** geometria, juntas e massas foram conferidas contra o CAD em três poses (maior desvio: 0,02 mm). **O modelo ainda não foi aberto no Gazebo**, porque não há Gazebo neste computador. Ganhos, atritos e estabilidade são ponto de partida.

![Modelo do Gazebo na pose de pega](imagens/gazebo_segurar.jpg)

> **Não abre no Gazebo Classic 11**, que é o usado no resto do `cr10twin`. Os SDF usam plugins e `<mimic>` do Gazebo novo (gz-sim). Para o Classic, aproveite as malhas, juntas, massas e taxels, e troque os plugins de física, contato e controle.

## Abrir

Precisa do Gazebo Harmonic (gz-sim 8) ou mais novo.

```bash
cd cad/mao_covvi_tatil
python3 conferir.py                              # termina em TUDO CERTO
export GZ_SIM_RESOURCE_PATH=$PWD/modelo
gz sim -r mundo_leve.sdf                         # comece por este
gz sim -r mundo.sdf                              # completo
```

Fechar a mão na lata, tirar o apoio e soltar depois (em outro terminal, com a simulação rodando):

```bash
gz topic -t /mao/trajetoria -m gz.msgs.JointTrajectory -p "$(cat modelo/mao_covvi_tatil/cena_lata.txt)"
# entre 3,1 s e 7,9 s depois do comando:
gz service -s /world/mao/remove --reqtype gz.msgs.Entity --reptype gz.msgs.Boolean --timeout 2000 --req 'name: "apoio", type: MODEL'
gz topic -e -t /mao/toque/a_indicador            # contato de um sensor
```

No modelo leve, use o `cena_lata.txt` da pasta `mao_covvi_tatil_leve`.

| Modelo | O que tem | Quando usar |
|---|---|---|
| `mao_covvi_tatil` | 250 elos: 12 rígidos, 46 dobras da capa e 192 trechos de fita, ligados por `<mimic>` | Visual fiel |
| `mao_covvi_tatil_leve` | Só os 12 elos rígidos, sem dobras nem laços de fita. As pontas dos dedos têm comando próprio, sem `<mimic>` | Controle, contato, aprendizado e qualquer motor de física |

O `<mimic>` só aparece no [histórico do gz-physics](https://github.com/gazebosim/gz-physics/blob/main/Changelog.md) para o motor **bullet-featherstone** (desde a 7.0.0). Por isso o `mundo.sdf` já escolhe esse motor. Em outro motor, dobras e laços podem ficar soltos.

## O que é cada camada

Nas fotos (`fotos/`), a prótese usa três camadas. Os nomes abaixo são os dos `visual` no SDF.

| Camada | Peças | Observação |
|---|---|---|
| Luva de malha, por baixo | `malha` | Só aparece no punho, então só o punho foi modelado |
| Capa de borracha preta | `base`, `polegar_base`, `*_proximal` | Superfície externa da capa. A peça é maciça: borracha e estrutura interna juntas, 1700 kg/m³ |
| Dobras da capa | `membrana_*`, `prega_*`, `anel_*`, `dobra_*` | Cada gomo gira uma fração do ângulo da junta. É isso que imita a borracha esticando |
| Proteções rígidas | `chapa`, `*_distal`, `junta_*` | Placa do dorso, dedais e articulações, em nylon |
| Tela, botões e punho | `tela`, `tela_icones`, `botao`, `botao_lateral`, `bossa_lateral`, `parafusos`, `colar`, `acoplamento`, `esferas` | Feitos pelas fotos |
| Luva tátil, por fora de tudo | `central_*`, `led_*`, `no_*`, `fita_*`, `laco_*`, `cobre_*`, `sensor_*`, `eletrodos_*`, `reforcos`, `espuma*` | Central K8 no dorso, um nó por dedo, sensor A na ponta e B na palma |

"Capa" aqui é a borracha da COVVI e "proteção" é a malha mais as peças rígidas. O autor da tese ainda não confirmou essa leitura.

## Eixos e juntas

+Z aponta para os dedos, −Y é o dorso, +Y a palma, −X o lado do polegar. A origem fica no eixo do punho. As malhas estão em mm (escala 0,001 no SDF). Os 12 elos rígidos têm o referencial na origem da mão aberta, então uma coordenada do CAD vale direto em qualquer um deles.

| Junta | Pai → filho | Ponto do eixo (mm) | Direção | Curso | Torque máx. |
|---|---|---|---|---|---|
| `oposicao_polegar` | base → polegar_base | −24,24; 12,55; 22,92 | 0; 0; −1 | 0 a 87,86° | 0,60 N·m |
| `flexao_polegar` | polegar_base → polegar_proximal | −45,95; 10,41; 21,66 | −0,149; 0,980; −0,131 | 0 a 41,27° | 0,12 N·m |
| `flexao_indicador` | base → indicador_proximal | −23,10; −14,76; 91,36 | −0,994; −0,100; −0,052 | 0 a 86,86° | 0,22 N·m |
| `flexao_medio` | base → medio_proximal | −3,36; −15,54; 94,38 | −0,991; −0,133; 0 | 0 a 86,86° | 0,22 N·m |
| `flexao_anelar` | base → anelar_proximal | 16,20; −10,89; 94,38 | −0,990; −0,133; 0,035 | 0 a 86,86° | 0,22 N·m |
| `flexao_mindinho` | base → mindinho_proximal | 32,92; −3,95; 84,33 | −0,979; −0,177; 0,104 | 0 a 86,86° | 0,16 N·m |

A ponta segue o primeiro segmento: polegar × 1,4813, indicador × 0,8811, médio × 0,8904, anelar × 0,8897, mindinho × 0,8685. As outras razões estão no SDF e em `partdown/main.asm.txt`.

Eixos e cursos vêm do modelo da COVVI usado na tese. Os torques são estimativas da simulação anterior, não dados do fabricante.

## Sensores

Cada sensor publica contato em `/mao/toque/<sensor>`, com `<sensor>` = `a_` ou `b_` mais o dedo. `taxels.csv` dá centro e normal dos 25 taxels de cada um, no referencial do elo (coluna `elo`), em mm.

Para ter 25 leituras: leve cada ponto de contato do mundo para o elo, ache o taxel mais próximo e some a força normal nele. Um taxel tem 1,8 × 1,8 mm e o passo é 2,6 mm. O índice `i` corre ao longo da fita e o `j` atravessa. **Isso é posição, não a ordem elétrica**: confira ROW/COL no esquemático do nó antes de comparar com dados reais.

O bullet-featherstone calcula a força do contato. Em outro motor, veja se o campo `wrench` vem preenchido.

Ciclo previsto de 1 ms (calculado, ainda não há firmware): SYNC até 0,06 ms e leitura dos 50 taxels até 0,5 ms. Depois vêm os quadros CAN FD: polegar e anelar de 0,45 a 0,62 ms, indicador e mindinho de 0,62 a 0,79 ms, médio de 0,79 a 0,96 ms. FDCAN1 leva polegar, indicador e médio; FDCAN2 leva anelar e mindinho.

## Resultado esperado na pega da lata

Valores da simulação de origem (3D Builds), com lata de 53 × 134 mm e 270 g, mão deitada a 80 mm do chão e oposição em 84°. Os dedos recebem comando de 80° (polegar 41°) e param na lata:

| Dedo | Para em | Torque de pico | Força de pico no sensor A |
|---|---|---|---|
| Polegar | 13,7° | 0,127 N·m | 2,4 N |
| Indicador | 25,4° | 0,224 a 0,227 N·m | 13,3 N |
| Médio | 33,5° | 0,224 N·m | 12,0 N |
| Anelar | 36,6° | 0,225 N·m | 15,9 N |
| Mindinho | 25,2° | 0,160 N·m | 14,3 N |

Use como ordem de grandeza: lá a lata chega carregada e é solta; aqui ela começa parada num apoio. Os sensores B não tocam a lata, e o polegar encosta sobretudo fora do sensor.

Para as cenas de toque, empurre no sentido −Y da mão, com rampa de 0,4 s: `sensor_a_medio` em (−7,2; 7,2; 151,8) mm com 3 N; `sensor_b_indicador` em (−19,5; 0,2; 76,5) mm com 4 N; `sensor_b_polegar` em (−24,1; 26,3; 30,3) mm com 4 N. Só o sensor tocado deve responder.

## Exato, modelado e estimado

- **Exato:** malhas da central e dos nós (arquivos das placas), cobre e serigrafia (Gerbers), eixos e cursos das juntas, desenho dos sensores.
- **Modelado pelas fotos e pela superfície da capa da tese:** capa, dobras, placa do dorso, tela, botão e punho.
- **Estimado:** densidades, atritos (borracha 0,9; sensor 0,4), torques, ganhos do controle e espumas. As espumas são sugestão de montagem e não estão no projeto das placas.
- **Massa:** 702 g calculados, não pesados.

## Limites conhecidos

- A capa não estica: cada dobra é um gomo rígido. Em repouso há 65 sobreposições pequenas, de até 1,9 mm. Durante o movimento chegam a 7,8 mm entre palma e polegar.
- `self_collide` está desligado. A partir de 67 a 80° os dedos entram na palma. Ligar exige antes tirar essas sobreposições.
- A colisão usa caixas na palma e cascos nos dedos. O primeiro segmento tem de 1,1 a 1,6 vez o volume da malha. `polegar_base` só colide pelo sensor B, como na simulação de origem.
- Dobras e trechos de fita têm um piso de massa (0,01 g) e de inércia, só para dar estabilidade. Se tremerem, reduza o passo ou use o modelo leve.
- As fitas têm o contorno novo, de duas ondas, que ainda espera o teste de papel. O pedido de 23/12 tem o contorno antigo, que não encaixa igual: difere de 4 a 14 mm, e a cauda do polegar não chega a J6.
- Os sensores B do anelar e do mindinho se sobrepõem cerca de 0,4 mm.
- A simulação não atesta segurança. Antes de usar na mão real, alguém qualificado precisa revisar isolamento, bateria, calor e pontos de aperto.

## Refazer do zero

Testado com Python 3.13, numpy 2.5.4, scipy 1.18.1, trimesh 5.2.1, vtk 9.6.2, fast_simplification 0.2.0 e shapely 2.2.0. Leva cerca de 2 minutos:

```bash
cd scripts
python sdf.py                        # superfície da capa (entradas/capa_luva.stl) em campo de distância
python mao.py                        # mão, capa, dobras e proteções
python eletronica.py                 # central, nós, fitas, sensores, espumas e taxels.csv
mkdir -p ../saida/partdown
python gera.py ../saida/partdown     # montagem em texto, com todas as juntas
python gera_sdf.py ../saida/partdown # modelos e mundos do Gazebo
cd .. && python conferir.py
```

Partindo só desta pasta, isso devolveu os mesmos arquivos da versão publicada, byte a byte. A única diferença foi o `design.json`, que guarda datas e a revisão de segurança.

| Pasta | Conteúdo |
|---|---|
| `modelo/`, `mundo*.sdf` | Modelos e mundos. São gerados: mude em `scripts/gera_sdf.py` |
| `scripts/mao.py` | **A capa e a mão.** Medidas das dobras, sulcos, placa e tela no começo de cada função |
| `scripts/juntas.py`, `cin.py` | Referencial de cada junta e quanto cada gomo acompanha |
| `entradas/` | Superfície da capa, juntas, Gerbers lidos e rotas das fitas |
| `extracao/` | Como as entradas saíram dos arquivos da tese. Só roda na pasta da tese, fora deste repositório: precisa das vizinhas `No_Tatil_2`, `PCB_Hand_Tactile_1`, `Teste_papel` e `ferramentas` |
| `partdown/` | Montagem em texto do 3D Builds: materiais, cores, juntas e cenas (`try_it.tab.txt`) |
| `referencia.json` | Posição de cada peça no CAD em três poses, usada pelo `conferir.py` |
| `fotos/` | Fotos da prótese real que serviram de modelo |

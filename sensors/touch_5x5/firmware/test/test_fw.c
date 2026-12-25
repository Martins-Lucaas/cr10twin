/* Harness de host: inclui o firmware inteiro e exercita a cadeia USB. */
#define main firmware_main
#include "../main.c"
#undef main

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>

/* ---- implementação dos stubs ---- */
static GPIO_TypeDef g_a, g_b, g_c, g_f;
GPIO_TypeDef *GPIOA = &g_a, *GPIOB = &g_b, *GPIOC = &g_c, *GPIOF = &g_f;
uint32_t stub_tim_counter = 0;
static uint8_t row_pins = 0;

void HAL_GPIO_Init(GPIO_TypeDef *p, GPIO_InitTypeDef *i) { (void)p;(void)i; }
void HAL_GPIO_WritePin(GPIO_TypeDef *p, uint16_t n, GPIO_PinState s) 
{
    /* pinos das linhas, na ordem dos bits 0..4 da máscara */
    int bit = p == GPIOF ? (n == GPIO_PIN_10 ? 0 : n == GPIO_PIN_5 ? 1 : 2)
            : p == GPIOC ? (n == GPIO_PIN_0 ? 3 : 4) : -1;
    if (bit >= 0) row_pins = (uint8_t)((row_pins & ~(1u << bit)) | ((unsigned)s << bit));
}
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *p, uint16_t n) { (void)p;(void)n; return GPIO_PIN_RESET; }
void HAL_DMA_Init(DMA_HandleTypeDef *h) { (void)h; }
void HAL_DMA_IRQHandler(DMA_HandleTypeDef *h) { (void)h; }
void HAL_ADC_Init(ADC_HandleTypeDef *h) { (void)h; }
void HAL_ADC_ConfigChannel(ADC_HandleTypeDef *h, ADC_ChannelConfTypeDef *c) { (void)h;(void)c; }
void HAL_ADC_Start_DMA(ADC_HandleTypeDef *h, uint32_t *b, uint32_t n) { (void)h;(void)b;(void)n; }
void HAL_TIM_Base_Init(TIM_HandleTypeDef *h) { (void)h; }
void HAL_TIM_Base_Start(TIM_HandleTypeDef *h) { (void)h; }
void HAL_TIMEx_MasterConfigSynchronization(TIM_HandleTypeDef *h, TIM_MasterConfigTypeDef *c) { (void)h;(void)c; }
void HAL_RCC_OscConfig(RCC_OscInitTypeDef *o) { (void)o; }
void HAL_RCC_ClockConfig(RCC_ClkInitTypeDef *c, uint32_t f) { (void)c;(void)f; }
void HAL_NVIC_SetPriority(IRQn_Type i, uint32_t a, uint32_t b) { (void)i;(void)a;(void)b; }
void HAL_NVIC_EnableIRQ(IRQn_Type i) { (void)i; }
void HAL_Init(void) {}
void SCB_EnableICache(void) {}
void HAL_Delay(uint32_t ms) { (void)ms; }
uint32_t stub_tick = 0;
uint32_t HAL_GetTick(void) { return stub_tick; }
void MX_USB_DEVICE_Init(void) {}
uint32_t __get_PRIMASK(void) { return 0; }
void __disable_irq(void) {}
void __enable_irq(void) {}

USBD_HandleTypeDef hUsbDeviceFS;
static USBD_CDC_HandleTypeDef cdc_ctx;

/* Canal fake: acumula tudo o que "sai" pelo USB. */
static uint8_t wire[1 << 20];
static size_t wire_len = 0;
static int cdc_force_busy = 0;

uint8_t CDC_Transmit_FS(uint8_t *buf, uint16_t len)
{
    if (cdc_force_busy || cdc_ctx.TxState != 0U) return USBD_BUSY;
    memcpy(wire + wire_len, buf, len);
    wire_len += len;
    cdc_ctx.TxState = 1U;          /* transferência em voo */
    return USBD_OK;
}
static void usb_complete(void) { cdc_ctx.TxState = 0U; }

static void usb_setup(void)
{
    hUsbDeviceFS.dev_state = USBD_STATE_CONFIGURED;
    hUsbDeviceFS.pClassData = &cdc_ctx;
    cdc_ctx.TxState = 0U;
    usb_head = usb_tail = 0; usb_dropped = 0;
    wire_len = 0; cdc_force_busy = 0;
}

/* Drena tudo, simulando o host completando cada transferência. */
static void drain_all(void)
{
    for (int i = 0; i < 100000 && usb_tail != usb_head; i++) {
        usb_buffer_process();
        usb_complete();
    }
}

static int fails = 0;
#define CHECK(c, msg) do { if (!(c)) { printf("  FALHOU: %s\n", msg); fails++; } } while (0)

/* ---------------- testes ---------------- */

static void t_formatters(void)
{
    char b[32]; uint16_t n;
    n = u32_to_dec(0, b);      b[n] = 0; CHECK(!strcmp(b, "0"), "u32 0");
    n = u32_to_dec(4095, b);   b[n] = 0; CHECK(!strcmp(b, "4095"), "u32 4095");
    n = u32_to_dec(4294967295u, b); b[n] = 0; CHECK(!strcmp(b, "4294967295"), "u32 max");
    n = u64_to_dec(0, b);      b[n] = 0; CHECK(!strcmp(b, "0"), "u64 0");
    n = u64_to_dec(4294967296ULL, b); b[n] = 0; CHECK(!strcmp(b, "4294967296"), "u64 2^32");
    n = u64_to_dec(18446744073709551615ULL, b); b[n] = 0;
    CHECK(!strcmp(b, "18446744073709551615"), "u64 max");
    printf("[ok] formatadores decimais\n");
}

/* O ADC deve sair EXATAMENTE como o snprintf antigo produzia. */
static void t_adc_frame_matches_old_format(void)
{
    uint16_t last_adc[NUM_TAXELS];
    usb_setup();
    for (int i = 0; i < NUM_TAXELS; i++) last_adc[i] = (uint16_t)(i * 170 + 3);
    send_adc_frame(last_adc, 1234567ULL);
    drain_all();
    wire[wire_len] = 0;

    char expect[512];
    int n = snprintf(expect, sizeof(expect),
        "ADC,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,t=%lu\r\n",
        last_adc[0],last_adc[1],last_adc[2],last_adc[3],last_adc[4],
        last_adc[5],last_adc[6],last_adc[7],last_adc[8],last_adc[9],
        last_adc[10],last_adc[11],last_adc[12],last_adc[13],last_adc[14],
        last_adc[15],last_adc[16],last_adc[17],last_adc[18],last_adc[19],
        last_adc[20],last_adc[21],last_adc[22],last_adc[23],last_adc[24],
        (unsigned long)1234567UL);
    (void)n;
    CHECK(!strcmp((char *)wire, expect), "linha ADC != formato antigo");
    if (strcmp((char *)wire, expect)) { printf("   novo: %s   velho: %s", wire, expect); }
    printf("[ok] frame ADC byte-a-byte igual ao snprintf original\n");
}

/* Buffer cheio descarta a linha INTEIRA — nunca meia linha. */
static void t_write_is_all_or_nothing(void)
{
    usb_setup();
    char big[USB_TX_BUFFER_SIZE];
    memset(big, 'x', sizeof(big));

    CHECK(usb_buffer_write(big, USB_TX_BUFFER_SIZE - 1) == true, "deveria caber SIZE-1");
    CHECK(usb_dropped == 0, "nao deveria descartar ainda");
    CHECK(usb_buffer_write("ABC", 3) == false, "deveria recusar, buffer cheio");
    CHECK(usb_dropped == 1, "contador de descarte");

    /* nada de 'A','B','C' entrou no ring */
    int found = 0;
    for (int i = 0; i < USB_TX_BUFFER_SIZE; i++) if (usb_tx_buffer[i] == 'A') found = 1;
    CHECK(!found, "linha recusada deixou bytes no buffer");
    printf("[ok] escrita all-or-nothing + contador de descarte\n");
}

/* packet[] nao pode ser tocado enquanto a transferencia esta em voo. */
static void t_no_inflight_overwrite(void)
{
    usb_setup();
    for (int i = 0; i < 40; i++) usb_buffer_write("0123456789ABCDEF", 16);  /* 640 B */

    usb_buffer_process();               /* 1a transferencia sai */
    size_t after_first = wire_len;
    CHECK(after_first > 0, "primeira transferencia deveria sair");

    /* Sem completar: toda chamada extra tem de ser no-op. */
    for (int i = 0; i < 10; i++) usb_buffer_process();
    CHECK(wire_len == after_first, "transmitiu com transferencia em voo");

    usb_complete();
    drain_all();
    CHECK(wire_len == 640, "bytes entregues != bytes escritos");

    for (size_t i = 0; i < wire_len; i++)
        CHECK(wire[i] == "0123456789ABCDEF"[i % 16], "sequencia corrompida");
    printf("[ok] nenhuma escrita em packet[] com transferencia em voo\n");
}

/* Nenhuma transferencia pode ser multiplo de 64 (evita o ZLP). */
static void t_never_multiple_of_max_packet(void)
{
    usb_setup();
    for (int i = 0; i < 200; i++) usb_buffer_write("0123456789ABCDEF", 16); /* 3200 B */

    int seen = 0;
    while (usb_tail != usb_head) {
        size_t before = wire_len;
        usb_buffer_process();
        size_t len = wire_len - before;
        if (len > 0) {
            CHECK(len % USB_PACKET_SIZE != 0, "transferencia multipla de 64 (precisaria de ZLP)");
            CHECK(len <= USB_TX_CHUNK, "transferencia acima do chunk");
            seen++;
        }
        usb_complete();
    }
    CHECK(seen > 1, "deveria ter varias transferencias");
    CHECK(wire_len == 3200, "total entregue errado");
    printf("[ok] ZLP evitado (%d transferencias, nenhuma multipla de 64)\n", seen);
}

/* Escrita que cruza o fim do ring tem de sair contigua e na ordem. */
static void t_ring_wraparound(void)
{
    usb_setup();
    /* empurra head/tail para perto do fim */
    for (int i = 0; i < 500; i++) { usb_buffer_write("0123456789ABCDEF", 16); }
    drain_all();
    CHECK(wire_len == 8000, "pre-carga");
    wire_len = 0;

    const char *pat = "WRAPPED-LINE-0123456789\r\n";
    uint16_t plen = (uint16_t)strlen(pat);
    for (int i = 0; i < 50; i++) CHECK(usb_buffer_write(pat, plen), "escrita apos wrap");
    drain_all();
    wire[wire_len] = 0;
    CHECK(wire_len == (size_t)plen * 50, "tamanho apos wrap");
    for (int i = 0; i < 50; i++)
        CHECK(!memcmp(wire + i * plen, pat, plen), "conteudo apos wrap");
    printf("[ok] wraparound do ring preserva ordem e conteudo\n");
}

/* micros64 continua monotonico depois da volta do TIM2 de 32 bits.
 * So faz sentido com TS_64BIT ligado; com ele desligado o teste verifica o
 * contrato oposto — que o valor eh o contador cru de 32 bits. */
#if TS_64BIT
static void t_timestamp_never_wraps(void)
{
    tim2_hi = 0; tim2_last = 0;
    stub_tim_counter = 0;                uint64_t a = micros64();
    stub_tim_counter = 4294967000u;      uint64_t b = micros64();
    stub_tim_counter = 100u;             uint64_t c = micros64();   /* deu a volta */
    stub_tim_counter = 4294967000u;      uint64_t d = micros64();
    stub_tim_counter = 50u;              uint64_t e = micros64();   /* segunda volta */

    CHECK(a < b, "monotonico antes da volta");
    CHECK(c > b, "monotonico ATRAVES da volta");
    CHECK(c == 4294967296ULL + 100ULL, "valor apos 1a volta");
    CHECK(d > c && e > d, "monotonico na 2a volta");
    CHECK(e == 2ULL * 4294967296ULL + 50ULL, "valor apos 2a volta");
    printf("[ok] timestamp de 64 bits monotonico atraves das voltas\n");
}
#else
static void t_timestamp_never_wraps(void)
{
    stub_tim_counter = 4294967000u;
    CHECK(micros64() == 4294967000ULL, "TS_64BIT=0 deve devolver o contador cru");
    stub_tim_counter = 100u;
    CHECK(micros64() == 100ULL, "TS_64BIT=0 da a volta, por contrato");
    printf("[ok] TS_64BIT=0: timestamp cru de 32 bits (cabe no uint32 do TouchFrame)\n");
}
#endif

/* CDC nao configurado: nada sai e nada se perde. */
static void t_not_configured_keeps_data(void)
{
    usb_setup();
    hUsbDeviceFS.dev_state = 0;   /* nao configurado */
    usb_buffer_write("HELLO", 5);
    for (int i = 0; i < 10; i++) usb_buffer_process();
    CHECK(wire_len == 0, "transmitiu sem estar configurado");
    CHECK(usb_tail != usb_head, "descartou dado do buffer");

    hUsbDeviceFS.dev_state = USBD_STATE_CONFIGURED;
    drain_all();
    wire[wire_len] = 0;
    CHECK(!strcmp((char *)wire, "HELLO"), "dado nao sobreviveu a reconexao");
    printf("[ok] dado preservado ate o CDC configurar\n");
}

/* append_ts nunca pode escrever fora do buffer, mesmo recebendo o offset mais
 * perigoso (cap-1). */
static void t_append_ts_never_overruns(void)
{
    char buf[40];
    const char canary = 0x7E;

    for (size_t cap = APPEND_TS_MAX; cap < sizeof(buf); cap++) {
        memset(buf, canary, sizeof(buf));
        uint16_t out = append_ts(buf, (uint16_t)(cap - 1), (uint16_t)cap,
                                 18446744073709551615ULL);
        CHECK(out <= cap, "append_ts devolveu offset alem do buffer");
        for (size_t k = cap; k < sizeof(buf); k++)
            CHECK(buf[k] == canary, "append_ts escreveu alem de cap");
        CHECK(buf[out - 1] == '\n' && buf[out - 2] == '\r',
              "linha deveria terminar em CRLF");
    }
    printf("[ok] append_ts respeita o teto do buffer\n");
}

/* ---- cadeia ISR -> fila -> texto ---- */

static void fw_reset(void)
{
    usb_setup();
    fq_head = fq_tail = 0; frames_lost = 0; triggers_missed = 0;
    base_frames = 0; current_row = 0; last_frame_ts = 0;
    frame_period_ms = FRAME_PERIOD_MS;
    memset(&cur_frame, 0, sizeof(cur_frame));
    memset(adc_base_sum, 0, sizeof(adc_base_sum));
    memset(I_buffer, 0, sizeof(I_buffer));
    memset(I_index, 0, sizeof(I_index));
    memset(template_idx_RA, 0, sizeof(template_idx_RA));
    memset(template_idx_SA, 0, sizeof(template_idx_SA));
    for (int i = 0; i < NUM_TAXELS; i++) {
        taxels[i].v_RA = taxels[i].v_SA = -65.0f;
        taxels[i].u_RA = taxels[i].u_SA = -13.0f;
    }
    CN.v_CN = CNF.v_CNF = CNS.v_CNS = -65.0f;
    CN.u_CN = CNF.u_CNF = CNS.u_CNS = -13.0f;
    init_template();
    tim2_hi = tim2_last = 0; stub_tim_counter = 1000;
    select_row(0);
}

/* Um disparo do ADC: le a linha que os PINOS dizem estar ativa. */
static void trigger(const uint16_t v[NUM_TAXELS])
{
    int row = -1;
    for (int r = 0; r < ROWS; r++) if (row_pins == row_masks[r]) row = r;
    CHECK(row >= 0, "os pinos nao selecionam exatamente uma linha");
    stub_tim_counter += TRIGGER_US;
    memcpy(adc_buffer, v + row * COLS, sizeof(adc_buffer));
    HAL_ADC_ConvCpltCallback(&hadc1);
}

static void frame(const uint16_t v[NUM_TAXELS]) { for (int r = 0; r < ROWS; r++) trigger(v); }

static void rest(uint16_t v[NUM_TAXELS])
{
    for (int i = 0; i < NUM_TAXELS; i++) v[i] = (uint16_t)(4000 - i);
    for (int n = 0; n < BASELINE_FRAMES; n++) { frame(v); fq_tail = fq_head; }
}

/* A versao antiga rodava uma mascara estatica: a sequencia de pinos nao pode
 * ter mudado, ou as gravacoes existentes trocariam de taxel. */
static void t_row_sequence_unchanged(void)
{
    uint16_t v[NUM_TAXELS] = {0};
    uint8_t old = 0x1E;
    fw_reset();
    for (int n = 0; n < 12; n++) {
        CHECK(row_pins == old, "sequencia de linhas mudou");
        old = (uint8_t)(((old << 1) | (old >> 4)) & 0x1F);
        trigger(v);
    }
    printf("[ok] sequencia de linhas identica a da mascara rotativa antiga\n");
}

static void t_frame_order_and_base(void)
{
    uint16_t v[NUM_TAXELS];
    fw_reset(); rest(v);
    for (int i = 0; i < NUM_TAXELS; i++)
        CHECK(fabsf(adc_base[i] - (float)(4000 - i)) < 0.01f, "repouso por taxel");
    frame(v);
    process_frames(); send_base_line(); drain_all(); wire[wire_len] = 0;
    CHECK(strstr((char *)wire, "ADC,4000,3999,3998,") == (char *)wire, "taxels fora de ordem");
    CHECK(strstr((char *)wire, "BASE,4000,3999,") != NULL, "linha BASE");
    CHECK(strstr((char *)wire, "RA,") == NULL && strstr((char *)wire, "SA,") == NULL,
          "spike em repouso");
    printf("[ok] frame na ordem dos taxels, BASE correta, repouso sem spike\n");
}

/* Spike leva o t e o adc do frame em que ocorreu, mesmo com o laco atrasado. */
static void t_spike_timestamp(void)
{
    uint16_t v[NUM_TAXELS];
    fw_reset(); rest(v);
    v[7] = 2000;
    int spikes = 0;
    for (int n = 0; n < 400; n++) {
        frame(v);
        if (n % 8 != 7) continue;           /* laco atende a cada 8 frames */
        uint32_t a = fq_tail, b = fq_head;
        Frame copy[8];
        for (uint32_t k = a; k < b; k++) copy[k - a] = frame_queue[k % FRAME_QUEUE];
        wire_len = 0; process_frames(); drain_all(); wire[wire_len] = 0;
        for (uint32_t k = 0; k < b - a; k++) if (copy[k].sa) {
            char e[64];
            CHECK(copy[k].sa == 1u << 7, "SA disparou em taxel sem carga");
            snprintf(e, sizeof(e), "\nSA,idx=7,adc=2000,t=%lu\r\n", (unsigned long)copy[k].t);
            CHECK(strstr((char *)wire, e) != NULL, "spike sem o t do proprio frame");
            spikes++;
        }
    }
    CHECK(spikes > 10, "taxel carregado deveria disparar SA");
    CHECK(frames_lost == 0, "8 frames cabem na fila");
    printf("[ok] spike carimbado com o t do proprio frame (%d spikes)\n", spikes);
}

/* A taxa do SA tem de ser a do modelo integrado em tempo real. */
static void t_neuron_runs_in_real_time(void)
{
    uint16_t v[NUM_TAXELS];
    fw_reset(); rest(v);
    v[12] = (uint16_t)lroundf(adc_base[12] * 0.85f);        /* Vn = 0,15 */
    int got = 0, ref = 0;
    float rv = -65.0f, ru = -13.0f;
    float I = G_SA * (adc_base[12] - v[12]) / adc_base[12];
    for (int n = 0; n < 4000; n++) {                        /* 4 s */
        frame(v);
        got += (frame_queue[(fq_head - 1) % FRAME_QUEUE].sa >> 12) & 1; fq_tail = fq_head;
        for (int k = 0; k < 5; k++) ref += izhikevich_step(&rv, &ru, I, A_SA, B_SA, C_SA, D_SA);
    }
    CHECK(abs(got - ref) <= 1, "SA fora do tempo real");
    printf("[ok] SA em tempo real: %.1f Hz (modelo %.1f Hz)\n", got / 4.0, ref / 4.0);
}

static void t_missed_and_lost_are_reported(void)
{
    uint16_t v[NUM_TAXELS];
    fw_reset(); rest(v);
    CHECK(triggers_missed == 0, "acusou perda que nao houve");
    trigger(v); trigger(v);
    stub_tim_counter += TRIGGER_US;                         /* um disparo perdido */
    trigger(v); trigger(v); trigger(v);
    CHECK(triggers_missed == 1, "disparo perdido nao contado");
    fq_tail = fq_head;
    for (unsigned n = 0; n < FRAME_QUEUE + 3; n++) frame(v);
    CHECK(frames_lost == 3, "frames alem da fila deveriam ser contados");
    send_stat_line(); drain_all(); wire[wire_len] = 0;
    CHECK(strstr((char *)wire, "STAT,drop=0,miss=1,lost=3,t=") == (char *)wire, "linha STAT");
    printf("[ok] disparo perdido e fila cheia aparecem no STAT\n");
}

int main(void)
{
    printf("== firmware touch_5x5/firmware/main.c ==\n");
    t_formatters();
    t_adc_frame_matches_old_format();
    t_write_is_all_or_nothing();
    t_no_inflight_overwrite();
    t_never_multiple_of_max_packet();
    t_ring_wraparound();
    t_timestamp_never_wraps();
    t_not_configured_keeps_data();
    t_append_ts_never_overruns();
    t_row_sequence_unchanged();
    t_frame_order_and_base();
    t_spike_timestamp();
    t_neuron_runs_in_real_time();
    t_missed_and_lost_are_reported();
    printf(fails ? "\n%d VERIFICACAO(OES) FALHARAM\n" : "\nTodas as verificacoes passaram\n", fails);
    return fails ? 1 : 0;
}

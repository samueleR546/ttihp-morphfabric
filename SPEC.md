# MorphFabric — Specifica Architetturale Congelata (Gate 0)

**Versione:** Gate 0 (Architecture Freeze)  
**Top-Level Module:** `tt_um_morphfabric` (`src/tt_um_morphfabric.v`, `src/sram_bb.v`)  
**Target Silicon:** IHP 130 nm CMOS5L (`ihp-sg13cmos5l`), Tiny Tapeout `8x4` tiles  
**Clock Target:** `50–60 MHz` (`CLOCK_PERIOD = 20 ns` / `clock_hz = 50000000` per chiusura CI conservativa; target nominale demo board RP2350 fino a `60 MHz` / `16.67 ns`)  
**Stato Gate 0:** Durante il Gate 0, `src/tt_um_morphfabric.v` implementa il controller smoke-test registrato su `RM_IHPSG13_1P_256x16_c2_bm_bist` per verificare lint, PDN e simulazione `cocotb` prima dell'implementazione completa in Milestone 2.

---

## 1. Target, Vincoli Fisici e Sequenza di Boot RP2350

### 1.1 Target di Processo, Area e Budget Celle Standard
- **PDK e Librerie:** IHP Open PDK `ihp-sg13cmos5l` (`sg13cmos5l_stdcell`, `sg13cmos5l_sram` collegata a `sg13g2_sram`).
- **Ingombro Tiny Tapeout (`info.yaml`):** `tiles: "8x4"` (8 colonne × 4 righe di tile CMOS5L; ogni tile misura circa `202 × 155 µm`, area complessiva die ~`1.0 mm²` con margini da `src/config.json`: `TOP_MARGIN_MULT: 1`, `BOTTOM_MARGIN_MULT: 1`, `LEFT_MARGIN_MULT: 6`, `RIGHT_MARGIN_MULT: 6`, `FP_SIZING: "absolute"`).
- **Macro SRAM Hard:** 1× `RM_IHPSG13_1P_256x16_c2_bm_bist` (`236.8 µm × 118.78 µm` ≈ `0.0281 mm²`), posizionata in `[3.36, 3.78]` µm con orientamento `FS` (`MX` in OpenDB) come da `src/config.json`.
- **Budget Celle Standard:** `< 18,000` standard cells massime + `1` macro SRAM (`< 60%` di utilizzazione su `8x4` tile; dimensionamento empirico stimato ~`12.2k–13.0k` celle dopo sintesi `flatten` su `sg13cmos5l_stdcell`), con densità iniziale di piazzamento `PL_TARGET_DENSITY_PCT: 60` per preservare margini di routing attorno ai pin della macro SRAM e alle barre di crossbar.
- **Zero Latch & Zero Loop Combinatori:** Obbligatori `DLATCH = 0` (`0` latch inferiti) e `scc = 0` (zero loop combinatori in Yosys).

### 1.2 Vincoli Temporali (`50–60 MHz`) e Budget Pad/Mux Tiny Tapeout
- **Periodo di Clock (`clk`):** `20 ns` (`clock_hz: 50000000`, `CLOCK_PERIOD: 20` in `src/config.json` per chiusura conservativa CI), con target fino a `60 MHz` (`16.67 ns`) sulla demo board Tiny Tapeout basata su RP2350 (`CLOCK_PORT: "clk"`, `RUN_CTS: 1`).
- **Budget Pad/Mux Esterno (~`10 ns` round-trip):** Sul chip Tiny Tapeout i segnali `ui_in`, `uo_out`, `uio_in`, `uio_out` e `uio_oe` attraversano il multiplexer di progetto condiviso ed i pad I/O, consumando fino a ~`10 ns` di ritardo round-trip esterno.
  - Il percorso combinatorio interno del fabric (`GBUS` → `L0_XBAR` → `L0_LUT4` → `MBUS` → `L1_XBAR` → `L1_LUT4` → `XOR` → `OBUS` / `l1_q.D` / `uio_out`) deve chiudere con ampio margine all'interno dei restanti ~`6–10 ns` allo slow corner (`sg13cmos5l_stdcell_slow_1p08V_125C.lib`), mantenendo `PL_RESIZER_HOLD_SLACK_MARGIN: 0.1` e `GRT_RESIZER_HOLD_SLACK_MARGIN: 0.05`.
  - Tutti gli ingressi asincroni `ui_in[7:0]` e `uio_in[3:0]` attraversano sincronizzatori a 2 flip-flop (`sync_bypass[1:0]` disattivabile solo per interfacce sincrone ad alta velocità).
  - Tutti gli ingressi funzionali della macro SRAM passano attraverso registri dedicati (`sram_*_q`) prima di raggiungere la macro (`DESIGN_REPAIR_BUFFER_OUTPUT_PORTS: 0`).

### 1.3 Reset Deterministico `rst_n` per Ogni Flip-Flop
Ogni flip-flop di `tt_um_morphfabric` deve possedere un reset asincrono attivo basso (`always @(posedge clk or negedge rst_n)`) verso uno stato deterministico noto (`0` X-state al rilascio del reset):
- **Stato di Controllo e Sicurezza (`!rst_n` e `running == 1'b0`):**
  - `running <= 1'b0` (fabric e periferica fermi; evita pilotaggi spurii prima del caricamento).
  - Quando `running == 1'b0`, la logica d'uscita hardware forza deterministicamente `uo_out[1:0] = 2'b00`, `uio_out[3:0] = 4'b0000` e `uio_oe[3:0] = 4'b0000` (alta impedenza sicura), nonché il blocco di tutti gli strobe di periferica su `OBUS`.
  - `bank_sel <= 1'b0` (attivo `bank_a`), `active_ctx <= 2'b00`, `standby_ctx <= 2'b00`.
  - `dma_busy <= 1'b0`, `morph_pending <= 1'b0`, `watchdog_fault <= 1'b0`.
  - `uio_oe[6]` forzato a `~uio_in[4]` (`CS_n`), `uio_oe[7,5,4] = 3'b000`.
- **Stato di Reset delle Shadow Bank (`bank_a`, `bank_b`):**
  - `reg [1023:0] bank_a, bank_b;` sono interamente resettati a `1024'd0` (`W[0..63] = 16'h0000`) tramite `rst_n`.
  - Poiché `running == 1'b0` forza già `uo_out[1:0]=0`, `uio_out[3:0]=0` e `uio_oe[3:0]=0` fino all'avvio esplicito (`0x03` / `0x07`), lo stato `1024'd0` garantisce assenza totale di latch o valori non inizializzati; nei contesti compilati caricati da SRAM, `compiler/morph_pack.py` imposta invece di default tutti i selettori `OBUS` non utilizzati a `4'd12` (`OBUS[12] = 1'b0`).
- **Datapath & Periferiche (`!rst_n`):** `l1_q[11:0] <= 12'd0`, contatori/prescaler `PRET0`/`PRET1` a `0`, puntatori e contatori `TX FIFO`/`RX FIFO` a `0`, registri a scorrimento TX/RX e contatori bit-stuffer a `0`, accumulatore CRC a `0` (`32'd0`), registri interfaccia SRAM a `0`, FSM Host SPI a `IDLE`.

### 1.4 Sequenza di Ricaricamento RP2350 dopo Mux Deselect / Power-Down
La macro SRAM `RM_IHPSG13_1P_256x16_c2_bm_bist` è memoria volatile e perde il proprio contenuto ad ogni power-down o deselezione del progetto tramite il multiplexer Tiny Tapeout (`ena = 0` o power-gating della tile). Ad ogni selezione/accensione di `tt_um_morphfabric`, il firmware RP2350 esegue obbligatoriamente la seguente sequenza:
1. **Reset Hardware:** Applicare `ena = 1`, `clk = 60 MHz` stabile, `uio_in[4]` (`CS_n`) = `1'b1`, `uio_in[7]` (`SCLK`) = `1'b0`, e mantenere `rst_n = 0` per `>= 10` cicli di `clk`.
2. **Rilascio Reset:** Portare `rst_n = 1` e attendere `>= 2` cicli. Il chip si trova in stato sicuro (`running = 0`, `uio_oe[3:0] = 4'b0000`, `bank_sel = 0`).
3. **Caricamento Contesti in SRAM (`0x01`):** Via Host SPI Mode 0 (`uio[7:4]`, `f_SCLK <= 5 MHz`), inviare il comando `0x01` (`WRITE_SRAM_WORD`, eventualmente in burst auto-incrementante da `64` word) per scrivere i contesti necessari (`ctx_id = 0..3`, indirizzi `0x00..0xFF`).
4. **Precaricamento Opzionale TX FIFO (`0x04`):** Se il protocollo inizia con una trasmissione, caricare i primi payload a 16 bit nella TX FIFO tramite il comando `0x04` (`PUSH_TX_FIFO`, finché `!tx_full`).
5. **Avvio Rapido (`0x03` `LOAD_AND_RUN_CTX`) oppure Avvio in Due Fasi (`0x07`):**
   - **Avvio rapido (raccomandato per boot immediato):** Inviare `[0x03] [0x00]` (`LOAD_AND_RUN_CTX`, `ctx_id = 0`). L'engine avvia il prefetch DMA di `~66` cicli del Contesto 0 nel banco standby, esegue al termine lo switch atomico in `1` ciclo (`bank_sel <= ~bank_sel`, `active_ctx = 0`) e porta automaticamente `running <= 1'b1`. Effettuare polling con `0x06` (`READ_STATUS`) finché `dma_busy == 0 && running == 1`.
   - **Avvio controllato in due fasi (`0x07` `WRITE_CTRL`, utile per precaricare anche il Contesto 1 prima di partire):**
     a) Inviare `CTRL = 8'h20` (`prefetch_ctx = 0, prefetch_trig = 1`) e attendere `dma_busy == 0` via `0x06`.
     b) Inviare `CTRL = 8'h10` (`force_morph = 1`) per attivare atomicamente il Contesto 0 (`active_ctx = 0`, `running` ancora `0`).
     c) Opzionalmente inviare `CTRL = 8'h60` (`prefetch_ctx = 1, prefetch_trig = 1`) e attendere `dma_busy == 0` così da avere già il Contesto 1 pronto nel banco standby.
     d) Inviare `CTRL = 8'h09` (`wd_clr = 1, run_en = 1`) per avviare `running <= 1'b1`.

---

## 2. Sottosistema SRAM, Engine Ping-Pong e Contratto PDN

### 2.1 Organizzazione della Macro `RM_IHPSG13_1P_256x16_c2_bm_bist`
- **Capacità Totale:** `256 × 16 bit = 4,096 bit`, partizionata in **4 contesti hardware** da `64` word × `16` bit ciascuno (`1,024` bit/contesto):
  $$A\_ADDR[7:0] = \{ctx\_id[1:0],\; word\_idx[5:0]\}$$
  - Contesto 0: `0x00 .. 0x3F`
  - Contesto 1: `0x40 .. 0x7F`
  - Contesto 2: `0x80 .. 0xBF`
  - Contesto 3: `0xC0 .. 0xFF`
- **Semantica Segnali Funzionali (da `test/sram_model/`):**
  - `A_MEN = 1'b1`: abilita accesso alla memoria.
  - `A_WEN = 1'b1`, `A_BM[15:0]`: scrittura; il bit `i` è scritto solo se `A_BM[i] == 1'b1` (`memory[addr] <= (memory[addr] & ~A_BM) | (A_DIN & A_BM)`). Per scritture intere di word da SPI si usa `A_BM = 16'hFFFF`.
  - `A_REN = 1'b1` (con `A_WEN = 1'b0`): lettura sincrona con latenza `1` ciclo di `A_CLK` (`A_DOUT` valido sul fronte successivo a quello in cui la SRAM campiona `A_ADDR`).

### 2.2 Dual Shadow Bank e Switch Atomico in 1 Ciclo (`bank_sel`)
Il fabric non legge mai direttamente la SRAM durante il funzionamento combinatorio. Due banchi di registri ombra da `1,024` bit ciascuno — `bank_a[1023:0]` e `bank_b[1023:0]` (organizzati come `64 × 16` bit per facilitare l'indirizzamento DMA word-by-word) — disaccoppiano l'esecuzione dal caricamento:
- Quando `bank_sel == 1'b0`: il fabric usa `cfg = bank_a`; il DMA scrive le word prefetched in `bank_b`.
- Quando `bank_sel == 1'b1`: il fabric usa `cfg = bank_b`; il DMA scrive le word prefetched in `bank_a`.
- **Switch Atomico Glitch-Free in 1 Ciclo:**
  $$\text{morph\_fire} = \big(\text{force\_morph\_req} \;\lor\; \text{morph\_pending} \;\lor\; (\text{running} \land \text{morph\_cond\_hit})\big) \land \neg \text{dma\_busy}$$
  Al fronte di salita di `clk` con `morph_fire == 1`:
  1. `bank_sel <= ~bank_sel;`
  2. `active_ctx <= standby_ctx;`
  3. `morph_pending <= 1'b0;`
  4. Se `preserve_state == 1'b0` (bit `W[57][6]` del contesto uscente), `l1_q[11:0] <= 12'd0`.
  
  Poiché tutte le `1,024` linee di configurazione commutano simultaneamente su un singolo flip-flop (`bank_sel`) verso un banco già integralmente validato (`!dma_busy`), non possono mai esistere stati transitori o glitch intermedi su LUT, crossbar o pin `uio_out`/`uio_oe`.

### 2.3 Prefetch Automatico in Background (`~66` Cicli) e Arbitraggio Prioritario Host SPI
- **Pipeline DMA a 66 Cicli:** A causa degli ingressi registrati sulla macro SRAM (`sram_*_q`, +1 ciclo) e della latenza interna di lettura sincrona della SRAM (`A_DOUT`, +1 ciclo), il trasferimento pipelined di `64` word richiede esattamente `64 + 2 = 66` cicli di `clk` (`~1.10 µs` a `60 MHz`):
  - Cicli `0 .. 63`: emissione richieste di lettura `sram_addr_q <= {target_ctx, dma_idx[5:0]}`, `sram_men_q <= 1`, `sram_ren_q <= 1`, `sram_wen_q <= 0`.
  - Cicli `1 .. 64`: la macro SRAM campiona `sram_*_q` e legge la cella.
  - Cicli `2 .. 65`: `A_DOUT` viene catturato nel banco standby (`bank_b[dma_pipe_idx]` se `bank_sel==0`, altrimenti `bank_a[dma_pipe_idx]`).
  - Al termine della pipeline (ciclo `65` → `66`): `dma_busy <= 1'b0` e `standby_ctx <= target_ctx`.
- **Arbitraggio Prioritario Host SPI (`0x01` / `0x02` vs DMA):**
  - La porta unica della SRAM è condivisa tra l'FSM DMA di prefetch e l'Host SPI Slave (`uio[7:4]`).
  - L'**Host SPI ha priorità stretta** sul DMA: quando un comando SPI `0x01` (scrittura SRAM) o `0x02` (lettura SRAM) genera un impulso sincronizzato `spi_sram_req`, l'arbitro concede immediatamente il ciclo successivo di `sram_*_q` all'operazione SPI e congela per `1` ciclo l'avanzamento di `dma_idx` (`dma_stall = spi_sram_req`).
  - Un registro di pipeline a 2 stadi (`dma_pipe_v[1:0]`, `dma_pipe_idx[1:0]`) traccia quali colpi di lettura in volo su `A_DOUT` appartengano al DMA anziché a SPI `0x02`, garantendo che nessuna word DMA vada persa o corrotta durante accessi SPI concorrenti.
- **Auto-Prefetch Post-Morph (`auto_prefetch`, `W[57][2]`):**
  - Se nel nuovo contesto attivato `auto_prefetch == 1'b1`, nel ciclo immediatamente successivo a `morph_fire` la macchina a stati lancia automaticamente un prefetch da `66` cicli del contesto `next_ctx[1:0]` (`W[57][1:0]`) nel banco appena liberato.
  - Se un evento di morph (`morph_cond_hit` o `force_morph`) si verifica mentre `dma_busy == 1'b1`, esso viene memorizzato in `morph_pending <= 1'b1` e scatta automaticamente al primo ciclo utile in cui `!dma_busy`.

### 2.4 Modalità Phase-Morphing vs Trimberger Time-Multiplexing (`tm_mode_en`, `tm_period`)
Il bit `W[57][3]` (`tm_mode_en`) seleziona il paradigma di riconfigurazione dinamica:
1. **Modalità Phase-Morphing Event-Driven (`tm_mode_en == 1'b0`):**
   Il cambio di contesto avviene su confini semantici del protocollo selezionati da `morph_cond[1:0]` (`W[57][5:4]`):
   - `2'b00`: Manuale (solo comando SPI `0x07` `force_morph`).
   - `2'b01`: Trigger da fabric `morph_req` (`OBUS[W[56][11:8]]`, rilevamento fronte di salita `0 -> 1`).
   - `2'b10`: `pret0_hit` (impulso di scadenza timer/slot PRET0).
   - `2'b11`: `rx_word_done` (impulso di completamento word RX shifter).
2. **Modalità Trimberger Cyclic Time-Multiplexing (`tm_mode_en == 1'b1`):**
   Un contatore ciclico a 8 bit `tm_cnt[7:0]` conta ad ogni ciclo con `running == 1'b1` da `0` a `tm_period[7:0]` (periodo = `tm_period + 1` cicli di clock), generando `morph_cond_hit` al raggiungimento di `tm_period`:
   - **Ping-Pong Veloce a 2 Contesti (`auto_prefetch == 1'b0`):** I due contesti risiedono già in `bank_a` e `bank_b`; la commutazione ciclica opera senza alcun accesso SRAM fino alla velocità massima di `1` ciclo (`tm_period = 0`, `60 MHz` context-rate), condividendo lo stato tramite `l1_q[11:0]` quando `preserve_state == 1`.
   - **Time-Multiplexing Ciclico a 3–4 Contesti via SRAM (`auto_prefetch == 1'b1`):** Ogni scadenza avvia l'auto-prefetch di `next_ctx` (`66` cicli); per evitare stalli su `dma_busy`, il firmware imposta `tm_period >= 8'd65` (`>= 66` cicli). Se `tm_period < 65`, `morph_pending` attende in sicurezza il termine del DMA (`!dma_busy`).

### 2.5 Contratto Elettrico e Fisico SRAM PDN (`ExtendPowerStripes` & Sign-Off)
Per soddisfare i requisiti IHP SG13CMOS5L e Tiny Tapeout senza errori `PDN-0232` / `PDN-0233` o violazioni LVS/IR-drop:
1. **Pin Obbligatori su `RM_IHPSG13_1P_256x16_c2_bm_bist` (`src/tt_um_morphfabric.v`):**
   - `A_DLY` collegato permanentemente a `1'b1` (obbligatorio sia per funzionamento silicon sia per check comportamentale in `test/sram_model/`).
   - Tutti i segnali BIST legati permanentemente a massa: `A_BIST_CLK=1'b0`, `A_BIST_EN=1'b0`, `A_BIST_MEN=1'b0`, `A_BIST_WEN=1'b0`, `A_BIST_REN=1'b0`, `A_BIST_ADDR=8'd0`, `A_BIST_DIN=16'd0`, `A_BIST_BM=16'd0`.
   - Tutti gli ingressi funzionali (`A_MEN`, `A_WEN`, `A_REN`, `A_ADDR`, `A_DIN`, `A_BM`) pilotati direttamente da flip-flop (`sram_*_q`); `A_CLK` connesso direttamente a `clk`.
2. **Allineamento PDN Metal4 e Step LibreLane (`src/config.json`, `src/pdn_cfg.tcl`, `librelane_plugin_sram_pdn.py`, `odb_stripes.py`):**
   - La tile CMOS5L possiede una griglia PDN single-layer verticale in `Metal4` (`FP_PDN_MULTILAYER: 0`), con passo `FP_PDN_VPITCH: 44.96` (`4 × 11.24 µm`), larghezza `FP_PDN_VWIDTH: 2.1`, spaziatura `FP_PDN_VSPACING: 3.52` (`5.62 µm` centro-centro VPWR–VGND) e offset `FP_PDN_VOFFSET: 6.15`.
   - La macro `sram` in `[3.36, 3.78]` (`FS`) allinea le colonne `Metal4` interne esattamente sotto le stripe verticali di tile.
   - `PDN_MACRO_CONNECTIONS` collega entrambe le rail di alimentazione (`"sram VPWR VGND VDD! VSS!"` e `"sram VPWR VGND VDDARRAY! VSS!"`).
   - La sostituzione step `"+OpenROAD.GeneratePDN": "Project.ExtendPowerStripes"` estende le stripe `Metal4` a piena altezza sulle colonne di alimentazione dell'array SRAM (`EXTEND_STRIPES_SRAM_ARRAY_EVERY_OTHER: true`), evitando i pin segnale `Metal4` e mantenendo `ERROR_ON_PDN_VIOLATIONS: 0`, `RUN_MAGIC_DRC: 0`, `ERROR_ON_ILLEGAL_OVERLAPS: 0` (la verifica DRC finale è delegata a KLayout nel workflow precheck Tiny Tapeout).
3. **Verifiche Sign-Off Fisiche Obbligatorie:** Controllo di caduta resistiva su `irdrop.rpt` ed estrazione/confronto **LVS** completo che confermi la connettività di `VDD!`, `VDDARRAY!` e `VSS!`.

---

## 3. Mappa Bit-Exact del Contesto da 1,024 Bit (`W[0..63]`)

Ogni contesto `cfg[1023:0]` è costituito da `64` word a `16` bit: `W[w] = cfg[16*w +: 16]` per `w = 0 .. 63`.

| Word | Nome Logico | Bit `[15:0]` (MSB → LSB) | Descrizione |
| :--- | :--- | :--- | :--- |
| `W[0..11]` | `L0_LUT[0..11]` | `tt[15:0]` | Tabelle di verità LUT4 livello 0 (`out = tt[{in3, in2, in1, in0}]`, `in0` = LSB). |
| `W[12..23]` | `L1_LUT[0..11]` | `tt[15:0]` | Tabelle di verità LUT4 livello 1 (`out = tt[{in3, in2, in1, in0}]`, `in0` = LSB). |
| `W[24..38]` | `L0_XBAR[239:0]` | `L0_XBAR[16*m +: 16]` (`m=0..14`) | Crossbar contigua a 240 bit: per `k=0..11, j=0..3`, `sel_in[j] = L0_XBAR[(k*20 + j*5) +: 5]` seleziona da `GBUS[31:0]`. |
| `W[39..50]` | `L1_XBAR[0..11]` | `{in3[3:0], in2[3:0], in1[3:0], in0[3:0]}` | Crossbar livello 1 per `L1_LUT[k]` (`k=0..11`): ogni campo da 4 bit seleziona da `MBUS[15:0]`. |
| `W[51]` | `L1_CTRL_LO` | `{l1_xor_en[3:0], l1_ff_en[11:0]}` | `[11:0]` = `l1_ff_en[11:0]`; `[15:12]` = `l1_xor_en[3:0]`. |
| `W[52]` | `UO_XOR_CTRL` | `{uo_out1_sel[3:0], uo_out0_sel[3:0], l1_xor_en[11:4]}` | `[7:0]` = `l1_xor_en[11:4]`; `[11:8]` = `uo_out0_sel`; `[15:12]` = `uo_out1_sel` (su `OBUS[15:0]`). |
| `W[53]` | `UIO_OUT_SEL` | `{uio_out3_sel[3:0], uio_out2_sel[3:0], uio_out1_sel[3:0], uio_out0_sel[3:0]}` | Selettori uscite bidirezionali `uio_out[3:0]` su `OBUS[15:0]`. |
| `W[54]` | `UIO_OE_SEL` | `{uio_oe3_sel[3:0], uio_oe2_sel[3:0], uio_oe1_sel[3:0], uio_oe0_sel[3:0]}` | Selettori enable `uio_oe_raw[3:0]` su `OBUS[15:0]` (default sicuro = `4'd12` = `0`). |
| `W[55]` | `trig_sel[3:0]` | `{crc_step_en[3:0], rx_sample_bit[3:0], rx_shift_en[3:0], tx_shift_en[3:0]}` | Trigger datapath & CRC selezionati su `OBUS[15:0]`. |
| `W[56]` | `trig_sel[7:4]` | `{fifo_evt[3:0], morph_req[3:0], pret1_sync[3:0], pret0_sync[3:0]}` | Trigger timer, morph & FIFO selezionati su `OBUS[15:0]`. |
| `W[57]` | `MORPH_CTRL` | `{tm_period[7:0], xor_src, preserve_state, morph_cond[1:0], tm_mode_en, auto_prefetch, next_ctx[1:0]}` | Controllo Phase-Morphing & Time-Multiplexing. |
| `W[58]` | `pret0_period` | `pret0_period[15:0]` | Periodo base timer PRET0 (`pret0_period + 1` tick prescalati). |
| `W[59]` | `PRET_CFG` | `{p1_wd_action[1:0], p1_mode[1:0], p1_prescale[3:0], p0_edge_src[1:0], p0_mode[1:0], p0_prescale[3:0]}` | Configurazione modalità, prescaler, DPLL edge & watchdog di PRET0 e PRET1. |
| `W[60]` | `pret1_period` | `pret1_period[15:0]` | Periodo / deadline timer & watchdog PRET1 (`pret1_period + 1` tick prescalati). |
| `W[61]` | `SER_CFG` | `{stuff_thresh[2:0], stuff_en, rx_auto, tx_auto, rx_lsb, tx_lsb, rx_len_m1[3:0], tx_len_m1[3:0]}` | Controllo shifters TX/RX 1–16 bit, auto-FIFO e bit-stuffer. |
| `W[62]` | `crc_poly` | `crc_poly[15:0]` | Polinomio CRC/LFSR (16 bit normali o 16 LSB per CRC-32/CRC-32C). |
| `W[63]` | `CRC_SYS_CFG` | `{debug_mux[3:0], sync_bypass[1:0], lfsr_mode, src_tx, reflect, xor_out, init_1, crc_width[4:0]}` | Configurazione motore CRC/LFSR (`crc_width == 5'd31` abilita il preset hardwired IEEE 802.3 CRC-32 `32'h04C11DB7` con `crc_poly == 16'h1DB7`, oppure CRC-32C `32'h1EDC6F41` con `16'h6F41`), `sync_bypass[1:0]` e `debug_mux`. |

### 3.1 Dettaglio Packing `L0_XBAR` (`W[24..38]`)
L'array contiguo `L0_XBAR[239:0]` occupa esattamente `15 × 16 = 240` bit (`cfg[623:384]`):
- `W[24+m] = L0_XBAR[16*m +: 16]` per `m = 0 .. 14`.
- Per `L0_LUT[k]` (`k = 0 .. 11`) ed ingresso `j` (`j = 0 .. 3`):
  $$\text{bit\_offset}(k, j) = k \cdot 20 + j \cdot 5$$
  $$\text{sel\_in}[k][j] = \text{L0\_XBAR}[(k \cdot 20 + j \cdot 5) \;+:\; 5] \in \{0 .. 31\}$$
  Quindi, ad esempio, per `k=11, j=3`, l'indice parte a `235` e occupa `L0_XBAR[239:235]` ≡ `W[38][15:11]`. Nessun bit resta inutilizzato.

### 3.2 Reset delle Shadow Bank e Default Sicuri dei Selettori `OBUS` Non Usati
All'asserzione di `rst_n = 0`, entrambi i banchi `reg [1023:0] bank_a, bank_b` vengono azzerati deterministicamente a `1024'd0`, mentre `running == 1'b0` forza in hardware `uo_out[1:0] = 2'b00`, `uio_out[3:0] = 4'b0000` e `uio_oe[3:0] = 4'b0000`. Nei contesti compilati caricati dalla SRAM, ogni selettore a 4 bit su `OBUS[15:0]` non utilizzato (in `W[52][15:8]`, `W[53]`, `W[54]`, `W[55]`, `W[56]`) **deve** essere impostato di default da `compiler/morph_pack.py` al valore `4'd12` (`OBUS[12] = 1'b0`), garantendo `0` su tutti i trigger, `uio_out` e `uio_oe` (tri-state sicuro) inattivi durante l'esecuzione.

---

## 4. Equazioni dei Bus, Macrocella `L1` e Dimostrazione DAG

### 4.1 Definizione Esatta dei Bus (`GBUS`, `MBUS`, `OBUS`)
1. **`GBUS[31:0]` (Global Bus — sorgente per `L0_XBAR`):**
   $$\texttt{GBUS[31:0]} = \{\texttt{crc\_match},\; \texttt{stuff\_hit},\; \texttt{rx\_word\_done},\; \texttt{tx\_fifo\_empty},\; \texttt{tx\_bit\_out},\; \texttt{pret0\_half},\; \texttt{pret1\_hit},\; \texttt{pret0\_hit},\; \texttt{l1\_q[11:0]},\; \texttt{uio\_in\_sync[3:0]},\; \texttt{ui\_in\_sync[7:0]}\}$$
   - `GBUS[7:0]` = `ui_in_sync[7:0]`
   - `GBUS[11:8]` = `uio_in_sync[3:0]`
   - `GBUS[23:12]` = `l1_q[11:0]` *(solo uscite registrate dei flip-flop `L1`)*
   - `GBUS[24]` = `pret0_hit`
   - `GBUS[25]` = `pret1_hit`
   - `GBUS[26]` = `pret0_half`
   - `GBUS[27]` = `tx_bit_out`
   - `GBUS[28]` = `tx_fifo_empty`
   - `GBUS[29]` = `rx_word_done`
   - `GBUS[30]` = `stuff_hit`
   - `GBUS[31]` = `crc_match`

2. **`MBUS[15:0]` (Middle Bus — sorgente per `L1_XBAR`):**
   $$\texttt{MBUS[15:0]} = \{\texttt{tx\_bit\_out},\; \texttt{pret0\_hit},\; \texttt{uio\_in\_sync[1:0]},\; \texttt{l0\_out[11:0]}\}$$
   - `MBUS[11:0]` = `l0_out[11:0]`
   - `MBUS[13:12]` = `uio_in_sync[1:0]`
   - `MBUS[14]` = `pret0_hit`
   - `MBUS[15]` = `tx_bit_out`

3. **`OBUS[15:0]` (Output & Trigger Bus — sorgente per `W[52..56]`):**
   $$\texttt{OBUS[15:0]} = \{\texttt{pret0\_half},\; \texttt{tx\_bit\_out},\; \texttt{1'b1},\; \texttt{1'b0},\; \texttt{l1\_out[11:0]}\}$$
   - `OBUS[11:0]` = `l1_out[11:0]`
   - `OBUS[12]` = `1'b0` *(costante zero / default safe)*
   - `OBUS[13]` = `1'b1` *(costante uno / OE fisso / pull-up logico)*
   - `OBUS[14]` = `tx_bit_out` *(uscita diretta zero-LUT per TX)*
   - `OBUS[15]` = `pret0_half` *(onda quadra 50% / clock SPI zero-LUT)*

### 4.2 Equazioni delle Celle `L0[k]` e `L1[k]` (`k = 0 .. 11`)
- **Livello `L0[k]`:**
  $$l0\_in_j[k] = \texttt{GBUS}[\texttt{L0\_XBAR}[(20k + 5j) +: 5]] \quad (j=0..3)$$
  $$l0\_out[k] = \texttt{W}[k]\big[\{l0\_in_3[k],\; l0\_in_2[k],\; l0\_in_1[k],\; l0\_in_0[k]\}\big]$$
- **Livello `L1[k]`:**
  $$l1\_in_j[k] = \texttt{MBUS}[\texttt{W}[39+k][4j +: 4]] \quad (j=0..3)$$
  $$l1\_lut\_out[k] = \texttt{W}[12+k]\big[\{l1\_in_3[k],\; l1\_in_2[k],\; l1\_in_1[k],\; l1\_in_0[k]\}\big]$$
  $$\texttt{l1\_post\_xor}[k] = \texttt{l1\_xor\_en}[k] \;?\; \big(\texttt{l1\_lut\_out}[k] \oplus (\texttt{xor\_src} \;?\; \texttt{l0\_out}[k \oplus 1] : \texttt{pret0\_half})\big) \;:\; \texttt{l1\_lut\_out}[k]$$
  - Registro `l1_q[k]` (sul fronte di salita di `clk` o reset asincrono `!rst_n`):
    - Se `!rst_n`: `l1_q[k] <= 1'b0`.
    - Altrimenti se `soft_rst`: `l1_q[k] <= 1'b0`.
    - Altrimenti se `morph_fire && !preserve_state` (`W[57][6]` attivo): `l1_q[k] <= 1'b0`.
    - Altrimenti se `running`: `l1_q[k] <= l1_post_xor[k]`.
    - Altrimenti (`!running`): `l1_q[k]` mantiene il proprio valore.
  - Multiplexer d'uscita:
    $$\texttt{l1\_out}[k] = \texttt{l1\_ff\_en}[k] \;?\; \texttt{l1\_q}[k] \;:\; \texttt{l1\_post\_xor}[k]$$

### 4.3 Dimostrazione Strutturale di DAG Stretto (Zero Loop Combinatori)
**Teorema:** Per qualunque configurazione di `1,024` bit caricata in `bank_a` o `bank_b`, il grafo combinatorio di `tt_um_morphfabric` è un grafo aciclico diretto (**DAG**) con `scc = 0`.

**Schema di Dimostrazione:**
1. **Invariante sui Segnali di Feedback (`GBUS`):** Tutti i `32` bit di `GBUS[31:0]` provengono esclusivamente da ingressi primari esterni (`ui_in`, `uio_in` o relativi 2-FF `*_sync`) oppure da funzioni booleane pure di **uscite Q di flip-flop**:
   - `l1_q[11:0]` è l'uscita Q dei 12 FF di `L1` (mai il nodo combinatorio `l1_out`).
   - `pret0_hit`, `pret1_hit`, `pret0_half` dipendono unicamente dai registri contatori/prescaler `PRET0`/`PRET1` (i segnali `pret0_sync`/`pret1_sync` da `OBUS` agiscono solo sincronicamente sui loro ingressi `D` al `posedge clk`).
   - `tx_bit_out`, `tx_fifo_empty`, `stuff_hit` dipendono solo dai registri `tx_shift_reg`, `tx_fifo_cnt`, `tx_ones_cnt`, `rx_ones_cnt` (nessuna dipendenza combinatoria da `tx_shift_en` o `rx_shift_en`).
   - `rx_word_done` è un impulso registrato `rx_word_done_q` (nessun percorso combinatorio da `rx_shift_en`).
   - `crc_match` è un comparatore puramente dipendente dal registro `crc_reg` (nessun percorso combinatorio da `crc_step_en`).
2. **Ordinamento Topologico Stretto dei Livelli:**
   $$\text{Stadio 0 (Sorgenti)}: \big\{\text{Primary In},\; \text{FF}.Q\big\} \;\longrightarrow\; \texttt{GBUS},\; \texttt{MBUS[15:12]}$$
   $$\text{Stadio 1 (L0)}: \texttt{GBUS} \;\longrightarrow\; \texttt{L0\_XBAR} \;\longrightarrow\; \texttt{L0\_LUT} \;\longrightarrow\; \texttt{l0\_out} \subseteq \texttt{MBUS[11:0]}$$
   $$\text{Stadio 2 (L1)}: \texttt{MBUS},\; \texttt{l0\_out}[k \oplus 1],\; \texttt{pret0\_half} \;\longrightarrow\; \texttt{L1\_XBAR} \;\longrightarrow\; \texttt{L1\_LUT} \;\longrightarrow\; \texttt{XOR} \;\longrightarrow\; \texttt{l1\_post\_xor}$$
   $$\text{Stadio 3 (Pozzi)}: \texttt{l1\_post\_xor} \;\longrightarrow\; \big\{\texttt{l1\_q.D},\; \texttt{OBUS[11:0]}\big\} \;\longrightarrow\; \big\{\text{Primary Out},\; \text{Trigger Sincroni FF}.D\big\}$$
3. Ogni arco combinatorio procede strettamente da uno stadio inferiore a uno stadio superiore (`0 → 1 → 2 → 3`). Poiché `OBUS` alimenta unicamente porte di uscita primaria del chip e ingressi `D`/enable campionati su `posedge clk`, non esiste alcun cammino chiuso combinatorio (`scc = 0` garantito strutturalmente). $\blacksquare$

---

## 5. Periferiche Hard (Hard Perimeter)

### 5.1 PRET0 & PRET1: Timer a Range 24+ Bit, DPLL Edge Sync e Watchdog a 1 Ciclo
- **Prescaler Potenza-di-2 (Range Effettivo ≥ 24 Bit):**
  Ogni timer `PRET0` (`W[58]`, `W[59][7:0]`) e `PRET1` (`W[60]`, `W[59][15:8]`) dispone di un prescaler a 15 bit `presc_cnt[14:0]` che divide `clk` per $2^{\texttt{prescale[3:0]}}$:
  $$\texttt{presc\_tick} = \big(\texttt{presc\_cnt} == ((16'\text{d}1 \ll \texttt{prescale}) - 16'\text{d}1)\big)$$
  Il contatore principale a 16 bit `cnt[15:0]` avanza ad ogni `presc_tick` fino a `period[15:0]` (periodo totale = $(\texttt{period}+1) \cdot 2^{\texttt{prescale}}$ cicli di `clk`):
  - Per `prescale = 4'd8` (÷256), il range raggiunge esattamente $2^{16} \times 2^8 = 2^{24} = 16,777,216$ cicli (`279.6 ms` a `60 MHz`, coprendo comodamente impulsi Ethernet `16 ms`, timeout I2C `25 ms`, e baud UART lenti).
  - Per `prescale = 4'd9 .. 4'd15` il range si estende fino a $2^{31}$ cicli (`35.8 s` a `60 MHz`).
- **Uscita `pret0_half` (Onda Quadra 50% per Manchester / SPI SCK):**
  $$\texttt{pret0\_half} = \big(\texttt{pret0\_cnt} \ge ((\texttt{pret0\_period} + 17'\text{d}1) \gg 1)\big)$$
  Produce `0` nella prima metà del periodo e `1` nella seconda metà (duty cycle `50%` esatto per ogni `pret0_period` dispari, utilizzato direttamente su `OBUS[15]` o nello stadio `XOR` di `L1` per codifica Manchester 10BASE-T).
- **Modalità `p0_mode[1:0]` e DPLL Edge Sync (`p0_edge_src[1:0]`):**
  - `2'b00`: Disabilitato (`pret0_cnt = 0`, `pret0_hit = 0`, `pret0_half = 0`).
  - `2'b01`: Periodico free-running (`pret0_sync` da `OBUS` azzera sincronicamente `pret0_cnt` e `presc0_cnt` mentre è alto).
  - `2'b10`: One-shot / Triggered (armato su `pret0_sync == 1`, conta fino a `pret0_period`, emette impulso `pret0_hit` di 1 ciclo e si arresta).
  - `2'b11`: **DPLL Edge-Synced Periodic** — ad ogni evento sul fronte selezionato da `p0_edge_src[1:0]`, riallinea istantaneamente `pret0_cnt <= 0` e `presc0_cnt <= 0` (bloccando il fronte di salita di `pret0_half` esattamente al centro di ciascun bit in UART RX e USB-LS 1.5 Mbps):
    - `p0_edge_src == 2'b00`: qualunque fronte (`^`) di `ui_in_sync[0]`
    - `p0_edge_src == 2'b01`: fronte di discesa di `ui_in_sync[0]`
    - `p0_edge_src == 2'b10`: qualunque fronte (`^`) di `uio_in_sync[0]`
    - `p0_edge_src == 2'b11`: fronte di discesa di `uio_in_sync[0]`
- **Modalità `p1_mode[1:0]` e Hardware Safety Watchdog a 1 Ciclo (`p1_wd_action[1:0]`):**
  - `p1_mode`: `2'b00` Disabilitato, `2'b01` Periodico (`pret1_sync` resetta `pret1_cnt`), `2'b10` One-shot deadline, `2'b11` **Watchdog Hardware** (ogni impulso/livello `pret1_sync == 1` "calcia" e riazzera `pret1_cnt <= 0`; se `pret1_cnt == pret1_period && presc1_tick && !pret1_sync`, scatta `pret1_hit` e si applica `p1_wd_action`):
  - `p1_wd_action[1:0]` (`W[59][15:14]`):
    - `2'b00`: Solo impulso `pret1_hit` su `GBUS[25]` (nessun fault).
    - `2'b01`: **1-Cycle Tri-State Clamp:** Al medesimo `posedge clk` del deadline miss (`1` ciclo dopo la scadenza), imposta `watchdog_fault <= 1'b1`, rilasciando istantaneamente le uscite bidirezionali di protocollo a `uio_oe[3:0] <= 4'b0000` (via gating `(running && !watchdog_fault) ? uio_oe_obus : 4'b0000`) ed esponendo `uo_out[3] = 1'b1`.
    - `2'b10`: **Tri-State Clamp + Halt:** Rilascia `uio_oe[3:0] <= 4'b0000`, imposta `watchdog_fault <= 1'b1` e porta `running <= 1'b0`.
    - `2'b11`: **Tri-State Clamp + Safe Morph:** Rilascia `uio_oe[3:0] <= 4'b0000`, imposta `watchdog_fault <= 1'b1` e forza richiesta di morphing verso `standby_ctx` appena `!dma_busy`.
  - Il flag `watchdog_fault` rimane latched fino a `wd_clr == 1`, `soft_rst == 1` (comando SPI `0x07`) oppure `!rst_n`.

### 5.2 Shifter Seriali 1–16 Bit, Doppia FIFO `8 × 16`, Bit-Stuffer & Sincronizzatori 2-FF
- **Sincronizzatori 2-FF (`W[63][11:10]`, `sync_bypass[1:0]`):**
  - `ui_in[7:0]` e `uio_in[3:0]` attraversano ciascuno 2 stadi FF su `posedge clk`.
  - `sync_bypass[0] == 1`: bypassa i 2 FF su `ui_in[7:0]` (`ui_in_sync = ui_in`).
  - `sync_bypass[1] == 1`: bypassa i 2 FF su `uio_in[3:0]` (`uio_in_sync = uio_in`, indispensabile per SPI sincrono ad alta frequenza o loopback a ciclo singolo).
- **TX & RX FIFO (`8 × 16` bit ciascuna):**
  - `TX FIFO` (8 word × 16 bit): scritta dal Host SPI (`0x04` `PUSH_TX_FIFO`), espone `tx_full` (`tx_cnt == 4'd8`) in `STATUS[4]` e `tx_fifo_empty` (`tx_cnt == 4'd0`) su `GBUS[28]`.
  - `RX FIFO` (8 word × 16 bit): letta dal Host SPI (`0x05` `POP_RX_FIFO`), espone `rx_empty` (`rx_cnt == 4'd0`) in `STATUS[5]` e `!rx_empty` su `uo_out[2]` (`host_irq`).
- **Shifter TX & RX Configurabili (`1 .. 16` bit, `W[61]`):**
  - Lunghezza word: `tx_len_m1[3:0] + 1` e `rx_len_m1[3:0] + 1` (`1..16` bit, es. `7` per 8 bit, `0` per 1 bit).
  - Ordine bit: `tx_lsb == 1` trasmette a partire dal bit `0` verso destra; `tx_lsb == 0` trasmette MSB-first a partire da `tx_shift_reg[tx_len_m1]`. Analogo per `rx_lsb` in ricezione (`rx_lsb == 1` inserisce nel bit `rx_len_m1` shiftando a destra; `rx_lsb == 0` inserisce in `[0]` shiftando a sinistra).
  - Auto-pop / Auto-push (`tx_auto`, `rx_auto`): se `1`, l'avvio/ricarica del TX shifter dalla TX FIFO e il push della word completata nella RX FIFO avvengono automaticamente sui confini di word; se `0`, sono comandati da `fifo_evt` (`W[56][15:12]`).
  - `rx_word_done` (`GBUS[29]`): impulso registrato di 1 ciclo (`rx_word_done_q`) emesso al completamento dell'ultimo bit valido della word RX.
- **Bit-Stuffer / Destuffer Consecutivo a `1` (`stuff_en`, `stuff_thresh[2:0]`, `W[61][15:12]`):**
  - Contatori separati a 3 bit `tx_ones_cnt[2:0]` e `rx_ones_cnt[2:0]` azzerati quando `!stuff_en`, su `soft_rst`, `fifo_clr` o quando viene osservato uno `0`.
  - **TX Stuffing:** Se `stuff_en && (tx_ones_cnt == stuff_thresh)` (es. `stuff_thresh = 3'd6` per USB Low-Speed = 6 `'1'` consecutivi), `tx_bit_out` è forzato a `1'b0`; sul successivo impulso `tx_shift_en`, il registro TX **non** avanza (congela la posizione del payload), viene trasmesso lo `'0'` di stuffing e `tx_ones_cnt` si azzera.
  - **RX Destuffing:** Se `stuff_en && (rx_ones_cnt == stuff_thresh)`, sul successivo `rx_shift_en` il bit campionato (`rx_sample_bit`, atteso `0`) viene scartato senza incrementare `rx_bit_cnt` né scrivere `rx_shift_reg`, e `rx_ones_cnt` si azzera.
  - `stuff_hit` (`GBUS[30]`): `(stuff_en && (tx_ones_cnt == stuff_thresh || rx_ones_cnt == stuff_thresh))` (puramente funzione di FF).

### 5.3 Motore CRC/LFSR Programmabile 1–32 Bit (`W[62]`, `W[63]`)
- **Larghezza Effettiva:** $N = \texttt{crc\_width[4:0]} + 1 \in \{1 .. 32\}$ bit, con maschera $\texttt{mask} = (33'\text{d}1 \ll N) - 33'\text{d}1$.
- **Selezione Polinomio (`poly_eff[31:0]`):**
  - Se `crc_width <= 5'd15`: `poly_eff = {16'h0000, crc_poly}` (supporta qualunque polinomio arbitrario fino a 16 bit, es. `0x0005` per USB CRC-5, `0x8005` per USB CRC-16, `0x1021` per CCITT/HDLC).
  - Se `crc_width > 5'd15` (in particolare `crc_width == 5'd31` per CRC a 32 bit):
    - `crc_width == 5'd31` abilita il preset hardwired **IEEE 802.3 Ethernet CRC-32** (`poly_eff = 32'h04C11DB7`) con `crc_poly == 16'h1DB7` (o preset 32-bit di default se `crc_poly == 16'h0000`/`16'h1DB7`).
    - `crc_poly == 16'h6F41` → `poly_eff = 32'h1EDC6F41` (**Castagnoli CRC-32C**).
    - Altrimenti → `poly_eff = {16'h0000, crc_poly}`.
- **Inizializzazione & Ingresso Dati:**
  - Su `soft_rst`, `fifo_clr`, o morph con `!preserve_state`: `crc_reg <= init_1 ? mask : 32'd0`.
  - Bit di ingresso: `data_bit = lfsr_mode ? 1'b0 : (src_tx ? tx_bit_out : trig_rx_sample_bit)`.
- **Equazione di Passo (su `posedge clk` quando `running && trig_crc_step_en`):**
  - Se `reflect == 1'b0` (MSB-first):
    $$\texttt{fb} = \texttt{crc\_reg}[\texttt{crc\_width}] \oplus \texttt{data\_bit}, \qquad \texttt{crc\_reg} \le \big((\texttt{crc\_reg} \ll 1) \oplus (\texttt{fb} \;?\; \texttt{poly\_eff} : 32'\text{d}0)\big) \mathbin{\&} \texttt{mask}$$
  - Se `reflect == 1'b1` (LSB-first): con `poly_rev` inversione dei bit di `poly_eff` sull'ampiezza $N$ (`bit i ↔ bit N-1-i`),
    $$\texttt{fb} = \texttt{crc\_reg}[0] \oplus \texttt{data\_bit}, \qquad \texttt{crc\_reg} \le \big((\texttt{crc\_reg} \gg 1) \oplus (\texttt{fb} \;?\; \texttt{poly\_rev} : 32'\text{d}0)\big) \mathbin{\&} \texttt{mask}$$
- **Uscita Letta (`0x08` `READ_CRC_32`) & Comparatore `crc_match` (`GBUS[31]`):**
  - Valore finale letto via SPI (estensione diagnostica opzionale `0x08`): `crc_final = (crc_reg ^ {32{xor_out}}) & mask`.
  - `crc_match` (`GBUS[31]`, puramente da FF `crc_reg`):
    - Se `xor_out == 1'b0`: `(crc_reg & mask) == 32'd0`.
    - Se `xor_out == 1'b1` e `reflect == 1'b1`, verifica i residui costanti esatti in `crc_reg`:
      - IEEE CRC-32 (`crc_width==31, crc_poly==16'h1DB7`): `crc_reg == 32'hDEBB20E3` (`~crc_reg == 32'h2144DF1C`)
      - CRC-32C (`crc_width==31, crc_poly==16'h6F41`): `crc_reg == 32'hB798B438` (`~crc_reg == 32'h48674BC7`)
      - USB CRC-16 (`crc_width==15, crc_poly==16'h8005`): `crc_reg[15:0] == 16'hB001`
      - HDLC/CCITT CRC-16 (`crc_width==15, crc_poly==16'h1021`): `crc_reg[15:0] == 16'hF0B8`
      - USB CRC-5 (`crc_width==4, crc_poly==16'h0005`): `crc_reg[4:0] == 5'h06`
      - Altro polinomio con `xor_out==1`: `(crc_reg & mask) == 32'd0` (ispezione residuo custom tramite `0x08`).

---

## 6. Pinout Completo e Protocollo Host SPI (`uio[7:4]`)

### 6.1 Mappa Pin Tiny Tapeout (`info.yaml`)

| Pin | Direzione | Nome Funzionale | Sorgente / Destinazione |
| :--- | :--- | :--- | :--- |
| `ui_in[7:0]` | Input | `proto_in[7:0]` | Ingressi dedicati (`ui[0]=UART_RX`, `ui[1]=UART_RX_ALT`, `ui[7:2]=gen_in`) → `GBUS[7:0]` |
| `uo_out[0]` | Output | `proto_out[0]` | `running ? OBUS[W[52][11:8]] : 1'b0` (`UART_TX` / uscita dedicata 0) |
| `uo_out[1]` | Output | `proto_out[1]` | `running ? OBUS[W[52][15:12]] : 1'b0` (uscita dedicata 1) |
| `uo_out[2]` | Output | `host_irq` | `~rx_empty` (IRQ verso RP2350: RX FIFO non vuota) |
| `uo_out[3]` | Output | `watchdog_fault` | Flag latched scadenza PRET1 watchdog |
| `uo_out[7:4]` | Output | `debug_mux[3:0]` | Mux diagnostico selezionato da `W[63][15:12]` |
| `uio[0..3]` | Bidir | `proto_io[3:0]` | `uio_out[i] = running ? OBUS[W[53][4i +: 4]] : 1'b0`; `uio_oe[i] = (running && !watchdog_fault) ? OBUS[W[54][4i +: 4]] : 1'b0` |
| `uio[4]` | Input | `host_spi_cs_n` | Host SPI Slave `CS_n` (attivo basso, `uio_oe[4] = 1'b0`) |
| `uio[5]` | Input | `host_spi_mosi` | Host SPI Slave `MOSI` (`uio_oe[5] = 1'b0`) |
| `uio[6]` | Tri-state Out | `host_spi_miso` | Host SPI Slave `MISO` (`uio_oe[6] = ~uio_in[4]`) |
| `uio[7]` | Input | `host_spi_sclk` | Host SPI Slave `SCLK` (`uio_oe[7] = 1'b0`) |

**Mappa `debug_mux[3:0]` (`W[63][15:12]` → `uo_out[7:4]`):**
- `4'h0`: `{bank_sel, active_ctx[1:0], dma_busy}`
- `4'h1`: `{pret1_hit, pret0_hit, pret0_half, running}`
- `4'h2`: `{tx_fifo_empty, tx_full, rx_empty, rx_word_done}`
- `4'h3`: `{crc_match, stuff_hit, tx_bit_out, morph_pending}`
- `4'h4`: `l1_q[3:0]` · `4'h5`: `l1_q[7:4]` · `4'h6`: `l1_q[11:8]` · `4'h7`: `l0_out[3:0]`
- `4'h8`: `l0_out[7:4]` · `4'h9`: `l0_out[11:8]` · `4'hA`: `uio_oe[3:0]` · `4'hB`: `uio_out[3:0]`
- `4'hC..4'hF`: `ui_in_sync[3:0]`, `ui_in_sync[7:4]`, `uio_in_sync[3:0]`, `4'b0000`.

### 6.2 Protocollo Host SPI Slave (Mode 0: `CPOL=0, CPHA=0`, MSB-First)
- **Temporizzazione SCLK:** Campionato con 2-FF nel dominio `clk` (`50–60 MHz`). Frequenza consigliata `f_SCLK <= 5 MHz` (massimo `6 MHz`, in modo che il mezzo periodo `>= 83 ns` garantisca almeno `4–5` cicli di `clk` per la risposta immediata sul byte `STATUS` di `0x06`).
- **Ordine Byte Multi-Byte:** Big-Endian (`DATA_H = [15:8]`, `DATA_L = [7:0]`; CRC `[31:24] .. [7:0]`).

| Cmd | Nome | Sequenza Byte (`MOSI` / `MISO`) | Azione / Framing Esatto |
| :--- | :--- | :--- | :--- |
| `0x01` | `WRITE_SRAM_WORD` | `MOSI`: `[0x01] [ADDR] [DATA_H] [DATA_L] ...` | Scrive word 16 bit a `ADDR={ctx[1:0], word[5:0]}` con `A_BM=16'hFFFF`. Burst auto-incrementante (`ADDR+1`) finché `CS_n=0`. |
| `0x02` | `READ_SRAM_WORD` | `MOSI`: `[0x02] [ADDR] [0x00] [0x00] [0x00]`<br>`MISO`: `[----] [----] [----] [RDATA_H] [RDATA_L]` | Legge word 16 bit da `ADDR` durante `[DUMMY]`; burst auto-incrementante se `CS_n=0`. |
| `0x03` | `LOAD_AND_RUN_CTX` | `MOSI`: `[0x03] [CTX_ID]` | Carica `ctx_id = CTX_ID[1:0]` dalla SRAM nel banco standby (`~66` cicli DMA), effettua switch atomico `bank_sel <= ~bank_sel` (`active_ctx <= ctx_id`) al completamento DMA e avvia l'esecuzione (`running <= 1'b1`). |
| `0x04` | `PUSH_TX_FIFO` | `MOSI`: `[0x04] [TX_HI] [TX_LO] ...` | Inserisce word 16 bit nella TX FIFO (profondità 8, se `!tx_full`). Supporta burst multi-word finché `CS_n=0`. |
| `0x05` | `POP_RX_FIFO` | `MOSI`: `[0x05] [0x00] [0x00] [0x00]`<br>`MISO`: `[----] [----] [RX_HI] [RX_LO]` | Estrae word 16 bit dalla RX FIFO (profondità 8, o `16'h0000` se `rx_empty`) durante `[DUMMY]`. Supporta burst multi-word finché `CS_n=0`. |
| `0x06` | `READ_STATUS` | `MOSI`: `[0x06] [0x00]`<br>`MISO`: `[----] [STATUS]` | `STATUS[7:0] = {watchdog_fault, dma_busy, rx_empty, tx_full, bank_sel, active_ctx[1:0], running}`. |
| `0x07` | `WRITE_CTRL` | `MOSI`: `[0x07] [CTRL]` | `CTRL[7:0] = {prefetch_ctx[1:0], prefetch_trig, force_morph, wd_clr, fifo_clr, soft_rst, run_en}`. |
| `0x08` | `READ_CRC_32` *(opzionale)* | `MOSI`: `[0x08] [0x00] [0x00]*4`<br>`MISO`: `[----] [----] [CRC3] [CRC2] [CRC1] [CRC0]` | Estensione diagnostica: cattura atomicamente `(crc_reg ^ {32{xor_out}}) & mask` durante `[DUMMY]` e trasmette `[31:24]..[7:0]`. |

- **Semantica Campi `CTRL` (`0x07`):**
  - `CTRL[0]` (`run_en`): bit persistente (`running <= CTRL[0]`).
  - `CTRL[1]` (`soft_rst`): impulso self-clearing; azzera `l1_q`, `PRET0/1`, shifter, `CRC`, `watchdog_fault`, `morph_pending` e forza `running <= 0` (preserva SRAM e `bank_a/b`).
  - `CTRL[2]` (`fifo_clr`): impulso self-clearing; svuota TX/RX FIFO, shifter e bit-stuffer.
  - `CTRL[3]` (`wd_clr`): impulso self-clearing; azzera `watchdog_fault` e il contatore PRET1.
  - `CTRL[4]` (`force_morph`): impulso self-clearing; commuta atomicamente `bank_sel <= ~bank_sel` appena `!dma_busy`.
  - `CTRL[5]` (`prefetch_trig`): impulso self-clearing; avvia DMA prefetch (`66` cicli) di `CTRL[7:6]` (`prefetch_ctx[1:0]`) nel banco standby se `!dma_busy`.

### 6.3 Raccomandazioni Pmod (`tinytapeout.com/specs/pinouts/`)
L'interfaccia Host SPI su `uio[7:4]` corrisponde esattamente alla **bottom row** dello standard Tiny Tapeout SPI Pmod (`uio[4]=CS_n, uio[5]=MOSI, uio[6]=MISO, uio[7]=SCK`), lasciando `uio[3:0]` (top row) più `ui[7:0]` / `uo[1:0]` completamente liberi per i Pmod di protocollo:

| Protocollo | Pmod Raccomandato (`tinytapeout.com/specs/pinouts/`) | Mappatura Pin su MorphFabric |
| :--- | :--- | :--- |
| **UART** | Tiny Tapeout UART Pmod (top row `uio`) / USB-UART su `ui[0]`-`uo[0]` | Standard Pmod: `uio[0]=CTS, uio[1]=TXD, uio[2]=RXD, uio[3]=RTS`; oppure dedicato `ui[0]=RXD, uo[0]=TXD` (`info.yaml`). |
| **SPI** | Digilent / TT SPI Pmod (top row `uio`) | `uio[0]=CS, uio[1]=MOSI, uio[2]=MISO, uio[3]=SCK` (allineato bit-a-bit a `tinytapeout.com/specs/pinouts/` e `info.yaml`). |
| **I2C** | TT I2C Pmod (top row `uio`) con pull-up esterni `2.2–4.7 kΩ` | Standard TT: `uio[0]=INT, uio[1]=RESET, uio[2]=SCL, uio[3]=SDA`; grazie alla crossbar su `uio[3:0]`, supporta anche `uio[0]=SCL, uio[1]=SDA` (`MBUS[13:12]`). Emulazione open-drain pilotando `uio_out=0` e modulando `uio_oe`. |
| **USB Low-Speed (1.5 Mbps)** | USB Pmod passivo (`1.5 kΩ` pull-up su `D-` verso `3.3V`, `22–33 Ω` serie) | `uio[0]=D+`, `uio[1]=D-` (differenziale `uio_out`/`uio_oe` + ingresso `MBUS[13:12]=uio_in_sync[1:0]` per decodifica J/K/SE0). |
| **10BASE-T Ethernet** | Pmod differenziale RX/TX (trasformatore Ethernet + comparatore/resistenze serie) | `uio[0]=TX+`, `uio[1]=TX-` (differenziale Manchester 20 MHz / 10 Mbps con `pret0_half` XOR), `uio[2]=RX_DATA` (da comparatore), `uio[3]=RX_VALID/AUX`. |

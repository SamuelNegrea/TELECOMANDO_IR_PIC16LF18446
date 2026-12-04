/*
 * TELECOMANDO_IR - PIC16F18446 (Curiosity Nano)
 * MPLAB X + XC8
 *
 * CLOCK:
 * - HFINTOSC 32 MHz
 *
 * USCITA IR:
 * - PWM6 hardware
 * - Timer2
 * - PWM6OUT assegnato a RA2 (DBG2 / LED0 sulla Curiosity Nano)
 *
 * PORTANTE:
 * - Periodo: 28.75 us
 * - Frequenza: 34.783 kHz
 * - HIGH: 5.75 us
 * - Duty cycle: 20%
 *
 * PROTOCOLLO:
 * - START: 69 cicli
 * - BIT 0: 22 cicli
 * - BIT 1: 44 cicli
 * - BLANK: 600 us
 * - Tastiera: una trama alla pressione; se il tasto resta
 *   premuto, una trama ogni 500 ms (inizio-inizio) fino al
 *   rilascio. Nessun numero minimo di trame.
 * - Pulsante di test RA0: una trama ogni 500 ms finche' premuto
 *
 * TASTIERA 8 righe x 4 colonne:
 * - Righe (uscite): RC0, RC1, RC2, RC3, RC4, RC5, RC6, RC7
 * - Colonne (ingressi con pull-up): RB4, RB5, RB6, RB7
 * - Tasto = riga * 4 + colonna (colonna 0 = RB4 ... 3 = RB7)
 *
 * PULSANTE DI TEST:
 * - RA0 (DBG0), attivo LOW, pull-up interna
 *   (abilitato con ENABLE_BUTTON_SCOPE_TEST)
 *
 * USCITA LED IR:
 * - RA2 (DBG2) = PWM6
 *
 * PIN LIBERI:
 * - RA4 (AN4) e RA5 (AN5): analogici, configurati come
 *   ingressi analogici
 * - RA1: libero (ICSPCLK / DBG1), lasciato come ingresso
 * - RA3: solo ingresso (MCLR)
 *
 * ATTENZIONE (Curiosity Nano):
 * - RA0 e RA1 sono condivisi con ICSPDAT / ICSPCLK.
 *   Programmare il PIC e testare senza debugger attivo.
 * - RA2 (uscita PWM6) e' collegato a LED0 della scheda: con il
 *   burst il LED0 si accende/lampeggia insieme alla portante.
 * - RC2 (riga 2) e' collegato a SW0 della scheda: non
 *   premerlo durante l'uso della tastiera.
 * - RB4 e RB6 (colonne 0 e 2) sono collegati alla porta
 *   seriale del debugger: eventuale traffico seriale
 *   puo' simulare la pressione di un tasto.
 *
 * WATCHDOG:
 * - DISATTIVATO (WDTE = 00): il WWDT non gira ne' da sveglio
 *   ne' in sleep, quindi non ci sono reset da watchdog e nessun
 *   risveglio da watchdog.
 * - Le chiamate CLRWDT() sono state lasciate nei cicli di
 *   attesa: con il watchdog spento non hanno effetto e
 *   permettono di riattivarlo cambiando solo il pragma.
 *
 * ALIMENTAZIONE (2 celle AA al litio in serie):
 * - Circa 3.0 V nominali, fino a ~3.4-3.6 V a pile nuove.
 * - Usare il PIC16F18446 (2.3-5.5 V), non l'LF (max 3.6 V).
 * - A 32 MHz serve VDD >= 2.5 V (oppure scendere a 16 MHz e
 *   ricalcolare Timer2).
 * - CONFIG2: BORV = 0 (soglia alta: 2.7 V tipici, 2.55 V min)
 *   cosi' il PIC non gira a 32 MHz sotto 2.5 V.
 * - CONFIG2: BOREN = 10 (BOR attivo da sveglio, spento in
 *   sleep): il BOR acceso in sleep costa ~11 uA a 3 V.
 * - VREGPM = 1 in sleep (impostato in gpio_init): circa
 *   0.4 uA di corrente base invece di ~18 uA a 3 V; il
 *   risveglio dell'HFINTOSC richiede ~85 us invece di ~11 us.
 * - Condensatore di bulk vicino a VDD per i picchi del LED IR.
 * - Pin inutilizzati: nel prodotto finale come uscite LOW
 *   (RA1 resta ingresso solo per sicurezza con il debugger).
 *
 * SLEEP:
 * - Dopo ogni tasto/pressione il PIC va in sleep.
 * - Righe tutte LOW + pull-up sulle colonne RB4..RB7: un tasto
 *   premuto porta a 0 la sua colonna e l'IOC (fronte di discesa)
 *   sveglia il PIC.
 * - Il watchdog e' spento: in sleep il PIC si sveglia solo per
 *   un evento IOC. Se un risveglio senza flag IOC dovesse
 *   comunque avvenire, il PIC torna a dormire.
 * - GIE = 0: dopo il risveglio si riparte dall'istruzione
 *   successiva a SLEEP, senza vettore di interrupt.
 *
 * MODALITA' TEST LED / BATTERIA (TEST_BATTERY_LED = 1):
 * - Alla pressione di un tasto il LED su RA2 si accende per
 *   10 s, poi LED e PIC si spengono (sleep). Un'altra pressione
 *   entro i 10 s fa ripartire i 10 s.
 * - Alla pressione si misura VDD (ADC sul riferimento interno
 *   FVR 1.024 V, riferimento ADC = VDD):
 *     VDD >= soglia (2.5 V): LED sempre acceso per 10 s
 *     VDD <  soglia        : LED lampeggiante, 0.5 s acceso e
 *                            1 s spento, per 10 s
 * - Il LED e' pilotato come uscita normale (nessun PWM, nessun
 *   invio di trame IR). Con TEST_BATTERY_LED = 0 il firmware
 *   torna al telecomando IR.
 *
 * PROTOTIPO: verificare temporizzazioni e uscita
 * PWM con oscilloscopio prima del collegamento del LED.
 */

#include <xc.h>
#include <stdint.h>
#include <stdbool.h>

/*
 * Watchdog disattivato (WDTE = 00).
 * Se il nome del valore non compila, copialo dalla finestra
 * Configuration Bits di MPLAB X ("Generate Source Code to
 * Output").
 */
#pragma config WDTE = OFF

/* =========================================================
   CONFIGURAZIONE GENERALE
   ========================================================= */

#define _XTAL_FREQ                 32000000UL

/* =========================================================
   PARAMETRI PROTOCOLLO IR
   ========================================================= */

#define SENDER_ID                  1u
#define STATUS_DEFAULT             0u

#define IR_START_CYCLES            69u
#define IR_BIT0_CYCLES             22u
#define IR_BIT1_CYCLES             44u

#define IR_BLANK_US                600u

#define KEY_DEBOUNCE_MS            20u

#define NO_KEY                     0xFFu
#define KEY_COUNT                  32u

/* 1 = pulsante di test su RA0 attivo, 0 = escluso */
/*
 * 1 = modalita' test LED / batteria (nessuna trama IR)
 * 0 = telecomando IR
 */
#define TEST_BATTERY_LED           1u

#if TEST_BATTERY_LED
#define ENABLE_BUTTON_SCOPE_TEST   0u
#else
#define ENABLE_BUTTON_SCOPE_TEST   1u
#endif

/* Parametri della modalita' test LED / batteria */
#define LED_ON_LEVEL               1u      /* livello del pin a LED acceso */
#define LOW_BATT_MV                2500u   /* soglia batteria scarica      */
#define BATT_SESSION_TICKS         20u     /* 20 x 500 ms = 10 s           */
#define BATT_BLINK_CYCLE_TICKS     3u      /* 0.5 s acceso + 1 s spento    */
#define BATT_NO_KEY_POLLS          20u     /* rilascio confermato (~28 ms) */

/* Trama inviata dal pulsante di test RA0 */
#define TEST_FRAME                 0xCAA9u

/* =========================================================
   TABELLA COMANDI: un messaggio diverso per ogni tasto
   ========================================================= */

/*
 * Indice tasto = riga * 4 + colonna  (0..31)
 *
 * Il campo COMMAND del frame e' di 6 bit (0..63).
 * I 32 codici usati sono tutti i valori a 6 bit con
 * numero PARI di bit a 1: due comandi qualsiasi differiscono
 * quindi in almeno 2 bit, e un errore su un solo bit non
 * puo' trasformare un comando in un altro valido
 * (protezione in piu' rispetto al CRC-4).
 *
 * Il codice 0x00 e' assegnato per ultimo (tasto 31).
 */

static const uint8_t key_command[KEY_COUNT] =
{
    /* Riga 0 */
    0x03u,  /* tasto  0 */
    0x05u,  /* tasto  1 */
    0x06u,  /* tasto  2 */
    0x09u,  /* tasto  3 */

    /* Riga 1 */
    0x0Au,  /* tasto  4 */
    0x0Cu,  /* tasto  5 */
    0x0Fu,  /* tasto  6 */
    0x11u,  /* tasto  7 */

    /* Riga 2 */
    0x12u,  /* tasto  8 */
    0x14u,  /* tasto  9 */
    0x17u,  /* tasto 10 */
    0x18u,  /* tasto 11 */

    /* Riga 3 */
    0x1Bu,  /* tasto 12 */
    0x1Du,  /* tasto 13 */
    0x1Eu,  /* tasto 14 */
    0x21u,  /* tasto 15 */

    /* Riga 4 */
    0x22u,  /* tasto 16 */
    0x24u,  /* tasto 17 */
    0x27u,  /* tasto 18 */
    0x28u,  /* tasto 19 */

    /* Riga 5 */
    0x2Bu,  /* tasto 20 */
    0x2Du,  /* tasto 21 */
    0x2Eu,  /* tasto 22 */
    0x30u,  /* tasto 23 */

    /* Riga 6 */
    0x33u,  /* tasto 24 */
    0x35u,  /* tasto 25 */
    0x36u,  /* tasto 26 */
    0x39u,  /* tasto 27 */

    /* Riga 7 */
    0x3Au,  /* tasto 28 */
    0x3Cu,  /* tasto 29 */
    0x3Fu,  /* tasto 30 */
    0x00u   /* tasto 31 */
};

/* =========================================================
   MASCHERE PIN TASTIERA
   ========================================================= */

/* Righe: RC0..RC7 (PORTC) */
#define ROWS_MASK_C                0xFFu

/* Colonne: RB4..RB7 (PORTB) */
#define COLS_MASK_B                0xF0u

/* =========================================================
   PARAMETRI PWM6 / TIMER2
   ========================================================= */

/*
 * Fosc = 32 MHz
 * Fosc/4 = 8 MHz
 * Tick Timer2 = 125 ns
 *
 * T2PR = 229
 *
 * Periodo:
 * (229 + 1) / 8 MHz = 28.75 us
 *
 * Frequenza:
 * 1 / 28.75 us = 34.7826 kHz
 *
 * Risoluzione PWM:
 * 4 * (T2PR + 1) = 920 conteggi
 *
 * Duty:
 * 184 / 920 = 20%
 *
 * HIGH:
 * 184 * 31.25 ns = 5.75 us
 */

#define IR_PWM_PR2                 229u
#define IR_PWM_DUTY_COUNTS         184u

/*
 * Timer2:
 * 1 conteggio = 125 ns
 *
 * 46 conteggi = 5.75 us
 */

#define IR_PWM_END_TMR2_COUNT      46u

/* =========================================================
   TIMER0 - PERIODO DI RIPETIZIONE (500 ms)
   ========================================================= */

/*
 * Fosc/4 = 8 MHz
 * Prescaler 1:64 = 125 kHz (8 us per conteggio)
 *
 * 500 ms = 62500 conteggi
 *
 * 65536 - 62500 = 3036 = 0x0BDC
 */

#define TMR0_PRELOAD               0x0BDCu

/* =========================================================
   VARIABILI DEBUG
   ========================================================= */

volatile uint16_t debug_last_frame = 0u;
volatile uint16_t debug_tx_count = 0u;

volatile uint8_t debug_last_key = NO_KEY;
volatile uint8_t debug_last_command = 0u;
volatile uint8_t debug_last_crc = 0u;

/* =========================================================
   INIZIALIZZAZIONE CLOCK
   ========================================================= */

static void clock_init(void)
{
    /*
     * NOSC = HFINTOSC
     * NDIV = 1:1
     */

    OSCCON1 = 0x60u;

    /*
     * HFINTOSC = 32 MHz
     */

    OSCFRQ = 0x07u;

    __delay_ms(1);
}

/* =========================================================
   INIZIALIZZAZIONE GPIO
   ========================================================= */

static void gpio_init(void)
{
    /*
     * Modalita' analogica / digitale
     *
     * PORTA: RA4 e RA5 analogici (AN4, AN5),
     *        gli altri digitali
     * PORTB, PORTC: tutti digitali
     */

    ANSELA = 0x30u;
    ANSELB = 0x00u;
    ANSELC = 0x00u;

    /*
     * Livelli iniziali:
     * - righe tutte HIGH (inattive)
     * - RA2 (PWM) LOW
     */

    LATA = 0x00u;
    LATB = 0x00u;
    LATC = ROWS_MASK_C;

    /*
     * PORTA:
     * RA0 = ingresso (pulsante di test, pull-up)
     * RA1 = ingresso (libero)
     * RA2 = uscita (PWM6 -> LED IR)
     * RA3 = ingresso (MCLR)
     * RA4 = ingresso analogico
     * RA5 = ingresso analogico
     */

    TRISA = 0x3Bu;

    /*
     * PORTB:
     * RB4..RB7 = ingressi (colonne)
     */

    TRISB = COLS_MASK_B;

    /*
     * PORTC:
     * RC0..RC7 = uscite (righe)
     */

    TRISC = 0x00u;

    /*
     * Pull-up sulle colonne RB4..RB7
     * e sul pulsante di test RA0
     */

    WPUA = 0x01u;
    WPUB = COLS_MASK_B;
    WPUC = 0x00u;

    /*
     * IOC disabilitato
     */

    IOCAP = 0x00u;
    IOCAN = 0x00u;
    IOCAF = 0x00u;

    IOCBP = 0x00u;
    IOCBN = 0x00u;
    IOCBF = 0x00u;

    IOCCP = 0x00u;
    IOCCN = 0x00u;
    IOCCF = 0x00u;

    PIE0bits.IOCIE = 0;

    /*
     * Sleep a basso consumo (solo dispositivi F):
     * corrente base ~0.4 uA invece di ~18 uA a 3 V.
     */

    VREGCONbits.VREGPM = 1;
}

/* =========================================================
   INIZIALIZZAZIONE PWM6 E TIMER2
   ========================================================= */

static void ir_pwm_init(void)
{
    /*
     * Disabilita PWM6
     */

    PWM6CONbits.EN = 0;

    /*
     * Polarita' normale
     */

    PWM6CONbits.POL = 0;

    /*
     * Timer2 spento durante la configurazione
     */

    T2CON = 0x00u;

    /*
     * PWM6 utilizza Timer2.
     * P6TSEL = 01
     */

    CCPTMRS1bits.P6TSEL = 0b01;

    /*
     * Clock Timer2 = Fosc/4
     */

    T2CLKCON = 0x01u;

    /*
     * Modalita' Free Running
     */

    T2HLT = 0x00u;

    /*
     * Nessuna sorgente esterna di reset
     */

    T2RST = 0x00u;

    /*
     * Periodo PWM
     */

    T2PR = IR_PWM_PR2;

    /*
     * Duty PWM a 10 bit
     */

    PWM6DCH =
        (uint8_t)(IR_PWM_DUTY_COUNTS >> 2);

    PWM6DCL =
        (uint8_t)((IR_PWM_DUTY_COUNTS & 0x03u) << 6);

    /*
     * Contatore iniziale
     */

    T2TMR = 0u;

    /*
     * Configurazione PPS:
     * PWM6OUT -> RA2
     *
     * 0x0D = PWM6OUT
     */

    INTCONbits.GIE = 0;

    PPSLOCK = 0x55u;
    PPSLOCK = 0xAAu;

    PPSLOCKbits.PPSLOCKED = 0;

    RA2PPS = 0x0Du;

    PPSLOCK = 0x55u;
    PPSLOCK = 0xAAu;

    PPSLOCKbits.PPSLOCKED = 1;

    /*
     * RA2 come uscita
     */

    TRISAbits.TRISA2 = 0;

    /*
     * Latch iniziale LOW
     */

    LATAbits.LATA2 = 0;

    /*
     * PWM6 e Timer2 rimangono spenti.
     * Verranno attivati durante i burst.
     */

    PWM6CONbits.EN = 0;
    T2CONbits.ON = 0;
}

/* =========================================================
   CRC-4
   Polinomio: x^4 + x + 1
   Init = 0
   Elaborazione LSB-first
   ========================================================= */

static uint8_t crc4_calculate(uint16_t payload12)
{
    uint8_t crc = 0u;
    uint8_t bit_index;
    uint8_t feedback;

    for (bit_index = 0u; bit_index < 12u; bit_index++)
    {
        feedback = (uint8_t)
            ((crc ^ (payload12 >> bit_index)) & 0x01u);

        crc >>= 1;

        if (feedback != 0u)
        {
            crc ^= 0x0Cu;
        }
    }

    return (uint8_t)(crc & 0x0Fu);
}

/* =========================================================
   COSTRUZIONE PAYLOAD
   ========================================================= */

static uint16_t build_payload(uint8_t sender,
                              uint8_t command,
                              uint8_t status)
{
    uint16_t payload = 0u;

    /*
     * Sender: 3 bit
     * Bit 0..2
     */

    payload |= (uint16_t)(sender & 0x07u);

    /*
     * Command: 6 bit
     * Bit 3..8
     */

    payload |= (uint16_t)
        ((uint16_t)(command & 0x3Fu) << 3);

    /*
     * Status: 3 bit
     * Bit 9..11
     */

    payload |= (uint16_t)
        ((uint16_t)(status & 0x07u) << 9);

    return payload;
}

/* =========================================================
   COSTRUZIONE FRAME
   ========================================================= */

static uint16_t build_frame(uint8_t sender,
                            uint8_t command,
                            uint8_t status)
{
    uint16_t payload;
    uint8_t crc;

    payload = build_payload(sender, command, status);

    crc = crc4_calculate(payload);

    debug_last_crc = crc;

    /*
     * CRC nei bit 12..15
     */

    return (uint16_t)
        (payload | ((uint16_t)crc << 12));
}

/* =========================================================
   GENERAZIONE BURST PWM
   ========================================================= */

/*
 * Genera un burst di N periodi PWM.
 *
 * Il flag TMR2IF segnala il match tra T2TMR e T2PR.
 *
 * La funzione:
 * 1. Azzera Timer2.
 * 2. Avvia PWM6 e Timer2.
 * 3. Conta N-1 periodi completi.
 * 4. Attende la fine della parte HIGH dell'ultimo periodo.
 * 5. Disabilita PWM6 e Timer2.
 *
 * La durata reale e il bordo di spegnimento devono essere
 * verificati con l'oscilloscopio.
 */

static void ir_carrier_burst(uint8_t cycles)
{
    uint8_t i;

    if (cycles == 0u)
    {
        return;
    }

    /*
     * Ferma PWM6 e Timer2
     */

    PWM6CONbits.EN = 0;
    T2CONbits.ON = 0;

    /*
     * Azzera Timer2
     */

    T2TMR = 0u;

    /*
     * Cancella il flag Timer2
     */

    PIR4bits.TMR2IF = 0;

    /*
     * Abilita PWM6
     */

    PWM6CONbits.EN = 1;

    /*
     * Avvia Timer2
     */

    T2CONbits.ON = 1;

    /*
     * Attende N-1 periodi completi.
     */

    for (i = 1u; i < cycles; i++)
    {
        /*
         * Attende il match TMR2 = PR2
         */

        while (PIR4bits.TMR2IF == 0)
        {
            ;
        }

        /*
         * Cancella il flag
         */

        PIR4bits.TMR2IF = 0;

        /*
         * Attende il riavvio del contatore.
         */

        while (T2TMR >= IR_PWM_PR2)
        {
            ;
        }
    }

    /*
     * Attende la fine della parte HIGH
     * dell'ultimo periodo.
     *
     * 46 conteggi * 125 ns = 5.75 us
     */

    while (T2TMR < IR_PWM_END_TMR2_COUNT)
    {
        ;
    }

    /*
     * Ferma il PWM.
     * Il latch di RA2 e' mantenuto LOW.
     */

    PWM6CONbits.EN = 0;

    LATAbits.LATA2 = 0;

    /*
     * Ferma Timer2
     */

    T2CONbits.ON = 0;

    /*
     * Cancella il flag
     */

    PIR4bits.TMR2IF = 0;
}

/* =========================================================
   INVIO SINGOLO BIT
   ========================================================= */

static void ir_send_bit(uint8_t bit_value)
{
    if (bit_value == 0u)
    {
        /*
         * BIT 0:
         * 22 periodi PWM
         */

        ir_carrier_burst(IR_BIT0_CYCLES);
    }
    else
    {
        /*
         * BIT 1:
         * 44 periodi PWM
         */

        ir_carrier_burst(IR_BIT1_CYCLES);
    }

    /*
     * Blank tra i bit:
     * 600 us senza portante
     */

    __delay_us(IR_BLANK_US);
}

/* =========================================================
   INVIO FRAME COMPLETO
   ========================================================= */

static void ir_transmit_frame(uint16_t frame)
{
    uint8_t bit_index;

    /*
     * START:
     * 69 periodi PWM
     */

    CLRWDT();

    ir_carrier_burst(IR_START_CYCLES);

    /*
     * Blank dopo START
     */

    __delay_us(IR_BLANK_US);

    /*
     * Trasmissione dei 16 bit LSB-first
     */

    for (bit_index = 0u; bit_index < 16u; bit_index++)
    {
        ir_send_bit(
            (uint8_t)((frame >> bit_index) & 0x01u)
        );
    }

    debug_last_frame = frame;
    debug_tx_count++;
}

/* =========================================================
   TASTIERA 8 righe x 4 colonne - GESTIONE RIGHE
   ========================================================= */

/*
 * Porta HIGH tutte le righe (inattive).
 */
static void keypad_rows_all_high(void)
{
    LATC = ROWS_MASK_C;
}

/*
 * Porta LOW la riga selezionata (0..7 = RC0..RC7).
 * Va chiamata dopo keypad_rows_all_high().
 */
static void keypad_row_select(uint8_t row)
{
    LATC &= (uint8_t)~(1u << row);
}

/* =========================================================
   SCANSIONE TASTIERA 8 x 4
   ========================================================= */

static uint8_t keypad_scan_raw(void)
{
    uint8_t row;
    uint8_t columns;
    uint8_t col;

    for (row = 0u; row < 8u; row++)
    {
        /*
         * Tutte le righe HIGH, poi LOW quella selezionata
         */

        keypad_rows_all_high();
        keypad_row_select(row);

        __delay_us(50);

        /*
         * Legge RB4..RB7
         */

        columns = (uint8_t)((PORTB >> 4) & 0x0Fu);

        if (columns != 0x0Fu)
        {
            for (col = 0u; col < 4u; col++)
            {
                if ((columns & (uint8_t)(1u << col)) == 0u)
                {
                    keypad_rows_all_high();

                    return (uint8_t)(row * 4u + col);
                }
            }
        }
    }

    keypad_rows_all_high();

    return NO_KEY;
}

/* =========================================================
   DEBOUNCE PRESSIONE TASTIERA
   ========================================================= */

static uint8_t keypad_read_debounced(void)
{
    uint8_t first;
    uint8_t second;
    uint8_t i;

    first = keypad_scan_raw();

    for (i = 0u; i < KEY_DEBOUNCE_MS; i++)
    {
        __delay_ms(1);
    }

    second = keypad_scan_raw();

    if (first == second)
    {
        return first;
    }

    return NO_KEY;
}

/* =========================================================
   ATTESA RILASCIO TASTIERA
   ========================================================= */

static void keypad_wait_release(void)
{
    uint8_t first;
    uint8_t second;

    do
    {
        CLRWDT();

        first = keypad_scan_raw();

        if (first == NO_KEY)
        {
            __delay_ms(KEY_DEBOUNCE_MS);

            second = keypad_scan_raw();

            if (second == NO_KEY)
            {
                break;
            }
        }

        __delay_ms(10);

    } while (1);
}

/* =========================================================
   SLEEP CON RISVEGLIO DA TASTO (INTERRUPT-ON-CHANGE)
   ========================================================= */

/*
 * Vero se uno dei flag IOC delle colonne (o del pulsante RA0)
 * indica un fronte di discesa.
 */
static bool ioc_event_pending(void)
{
    if ((IOCBF & COLS_MASK_B) != 0u)
    {
        return true;
    }

#if ENABLE_BUTTON_SCOPE_TEST
    if ((IOCAF & 0x01u) != 0u)
    {
        return true;
    }
#endif

    return false;
}

/*
 * Vero se un tasto (o il pulsante RA0) e' gia' premuto:
 * in quel caso non ci sarebbe nessun fronte da rilevare.
 */
static bool input_already_low(void)
{
    if ((((uint8_t)(PORTB >> 4)) & 0x0Fu) != 0x0Fu)
    {
        return true;
    }

#if ENABLE_BUTTON_SCOPE_TEST
    if (PORTAbits.RA0 == 0)
    {
        return true;
    }
#endif

    return false;
}

static void sleep_until_key(void)
{
    /*
     * Righe tutte LOW: un tasto premuto porta a 0
     * la propria colonna.
     */

    LATC = 0x00u;

    __delay_us(50);

    /*
     * IOC su fronte di discesa: RB4..RB7 (e RA0 se abilitato)
     */

    IOCBP = 0x00u;
    IOCBN = COLS_MASK_B;
    IOCBF = 0x00u;

#if ENABLE_BUTTON_SCOPE_TEST
    IOCAP = 0x00u;
    IOCAN = 0x01u;
    IOCAF = 0x00u;
#endif

    /*
     * Se un ingresso e' gia' basso non si dorme:
     * il main rilegge subito la tastiera.
     */

    if (!input_already_low())
    {
        PIE0bits.IOCIE = 1;
        INTCONbits.GIE = 0;       /* niente vettore: riparte dopo SLEEP */

        do
        {
            CLRWDT();

            SLEEP();
            NOP();

            /*
             * Se nessun flag IOC e' attivo il risveglio e'
             * spurio: si torna a dormire.
             */

        } while (!ioc_event_pending());
    }

    /*
     * Ripristino
     */

    PIE0bits.IOCIE = 0;

    IOCBN = 0x00u;
    IOCBP = 0x00u;
    IOCBF = 0x00u;

#if ENABLE_BUTTON_SCOPE_TEST
    IOCAN = 0x00u;
    IOCAP = 0x00u;
    IOCAF = 0x00u;
#endif

    LATC = ROWS_MASK_C;
}

/* =========================================================
   TIMER0 - PERIODO DI RIPETIZIONE 500 ms
   ========================================================= */

static void timer0_init(void)
{
    T0CON0bits.T0EN = 0;

    /*
     * Clock: Fosc/4 = 8 MHz
     * Prescaler: 1:64
     * Timer0: 125 kHz
     */
    T0CON1 = 0x46u;

    /* Modalita' 16 bit, postscaler 1:1 */
    T0CON0 = 0x10u;

    TMR0H = (uint8_t)(TMR0_PRELOAD >> 8);
    TMR0L = (uint8_t)TMR0_PRELOAD;

    PIR0bits.TMR0IF = 0;
}

static void timer0_start_period(void)
{
    T0CON0bits.T0EN = 0;

    TMR0H = (uint8_t)(TMR0_PRELOAD >> 8);
    TMR0L = (uint8_t)TMR0_PRELOAD;

    PIR0bits.TMR0IF = 0;

    T0CON0bits.T0EN = 1;
}

/*
 * Attende l'overflow (500 ms dall'avvio) e ferma il timer.
 * Dopo il ritorno sono trascorsi ALMENO 500 ms dall'inizio
 * dell'ultima trama.
 */
static void timer0_wait_period(void)
{
    while (PIR0bits.TMR0IF == 0)
    {
        CLRWDT();
    }

    T0CON0bits.T0EN = 0;

    PIR0bits.TMR0IF = 0;
}

/*
 * Attende la fine dei 500 ms dall'inizio della trama,
 * controllando nel frattempo il rilascio del tasto.
 *
 * Ritorna true se il tasto e' stato rilasciato (conferma con
 * debounce): in tal caso Timer0 viene fermato subito.
 * Ritorna false se i 500 ms sono trascorsi con il tasto
 * ancora premuto.
 */
static bool timer0_wait_period_or_release(uint8_t key)
{
    while (PIR0bits.TMR0IF == 0)
    {
        CLRWDT();

        if (keypad_scan_raw() != key)
        {
            __delay_ms(KEY_DEBOUNCE_MS);

            if (keypad_scan_raw() != key)
            {
                T0CON0bits.T0EN = 0;

                PIR0bits.TMR0IF = 0;

                return true;
            }
        }
    }

    T0CON0bits.T0EN = 0;

    PIR0bits.TMR0IF = 0;

    return false;
}

#if TEST_BATTERY_LED

/* =========================================================
   MODALITA' TEST LED / BATTERIA
   ========================================================= */

static void led_set(bool on)
{
    if (on)
    {
        LATAbits.LATA2 = (LED_ON_LEVEL != 0u) ? 1 : 0;
    }
    else
    {
        LATAbits.LATA2 = (LED_ON_LEVEL != 0u) ? 0 : 1;
    }
}

/*
 * Misura VDD in mV.
 *
 * L'ADC (12 bit, riferimento = VDD) legge il riferimento
 * interno FVR 1.024 V:
 *
 *     ADC = 4096 * 1.024 V / VDD
 *     VDD [mV] = 1024 * 4096 / ADC = 4194304 / ADC
 *
 * Tolleranza dell'FVR 1x: +/-4 % (con VDD >= 2.5 V), quindi
 * la soglia e' precisa a circa +/-100 mV a 2.5 V.
 */
static uint16_t measure_vdd_mv(void)
{
    uint32_t sum = 0u;
    uint16_t adc;
    uint8_t i;

    /* FVR acceso, buffer ADC 1x (1.024 V) */
    FVRCON = 0x81u;

    /* Avvio FVR: 60 us tipici (FVRRDY e' sempre 1) */
    __delay_us(100);

    ADREF = 0x00u;            /* VREF+ = VDD, VREF- = VSS      */
    ADPCH = 0x3Eu;            /* canale: FVR Buffer 1          */
    ADACQ = 16u;              /* acquisizione 16 TAD           */
    ADCON0 = 0x94u;           /* ON, clock FRC, giustif. a dx  */

    for (i = 0u; i < 8u; i++)
    {
        ADCON0bits.GO = 1;

        while (ADCON0bits.GO)
        {
            ;
        }

        adc = (uint16_t)(((uint16_t)ADRESH << 8) | ADRESL);

        sum += adc;
    }

    /* ADC e FVR spenti */
    ADCON0 = 0x00u;
    FVRCON = 0x00u;

    adc = (uint16_t)(sum / 8u);

    if (adc == 0u)
    {
        adc = 1u;
    }

    return (uint16_t)(4194304UL / adc);
}

/*
 * Sessione LED: parte alla prima pressione di un tasto.
 * Si chiude dopo 10 s senza nuove pressioni, con il LED spento.
 *
 * Il tempo e' scandito da Timer0 a tick di 500 ms.
 * Una nuova pressione (dopo il rilascio del tasto precedente)
 * rimisura la batteria e riparte dai 10 s.
 */
static void battery_led_session(void)
{
    uint8_t ticks_left;
    uint8_t phase;
    uint8_t key;
    uint8_t no_key_polls;
    bool low_batt;
    bool armed;
    bool restart;

    do
    {
        restart = false;

        /*
         * LED acceso, poi misura di VDD sotto carico
         */

        led_set(true);

        __delay_ms(5);

        low_batt = (measure_vdd_mv() < LOW_BATT_MV);

        ticks_left = BATT_SESSION_TICKS;
        phase = 0u;

        /*
         * Il tasto e' ancora premuto: una nuova pressione e'
         * accettata solo dopo averlo visto rilasciato.
         */

        armed = false;
        no_key_polls = 0u;

        while ((ticks_left > 0u) && !restart)
        {
            timer0_start_period();

            /*
             * Stato del LED in questo tick da 500 ms:
             * - batteria buona: sempre acceso
             * - batteria scarica: acceso 1 tick, spento 2 tick
             */

            if (low_batt)
            {
                led_set(phase == 0u);
            }
            else
            {
                led_set(true);
            }

            /*
             * Attende la fine del tick controllando la tastiera
             */

            while (PIR0bits.TMR0IF == 0)
            {
                CLRWDT();

                key = keypad_scan_raw();

                if (key == NO_KEY)
                {
                    if (no_key_polls < BATT_NO_KEY_POLLS)
                    {
                        no_key_polls++;
                    }
                    else
                    {
                        armed = true;
                    }
                }
                else
                {
                    no_key_polls = 0u;

                    if (armed)
                    {
                        __delay_ms(KEY_DEBOUNCE_MS);

                        if (keypad_scan_raw() == key)
                        {
                            /* Nuova pressione: riparte da capo */
                            restart = true;

                            break;
                        }
                    }
                }

                __delay_ms(1);
            }

            T0CON0bits.T0EN = 0;

            PIR0bits.TMR0IF = 0;

            if (restart)
            {
                break;
            }

            ticks_left--;

            phase++;

            if (phase >= BATT_BLINK_CYCLE_TICKS)
            {
                phase = 0u;
            }
        }

    } while (restart);

    /*
     * Fine dei 10 s: LED spento
     */

    led_set(false);
}

#endif /* TEST_BATTERY_LED */

/* =========================================================
   TRASMISSIONE DA PULSANTE DI TEST RA0
   ========================================================= */

#if ENABLE_BUTTON_SCOPE_TEST

static void process_button_ir(void)
{
    while (1)
    {
        /* Avvia il timer prima della trasmissione */
        timer0_start_period();

        /* Trasmette una sola trama */
        ir_transmit_frame(TEST_FRAME);

        /* Attende 500 ms dall'inizio della trama */
        timer0_wait_period();

        /* Controlla se il pulsante e' stato rilasciato */
        if (PORTAbits.RA0 != 0)
        {
            /* Attende la stabilizzazione del contatto */
            __delay_ms(KEY_DEBOUNCE_MS);

            /* Conferma il rilascio */
            if (PORTAbits.RA0 != 0)
            {
                break;
            }
        }
    }
}

#endif

/* =========================================================
   TRASMISSIONE DA TASTIERA
   ========================================================= */

static void process_key(uint8_t key)
{
    uint16_t frame;
    uint8_t command;

    /*
     * Messaggio associato al tasto
     */

    command = key_command[key];

    /*
     * Costruisce il frame
     */

    frame = build_frame(
        SENDER_ID,
        command,
        STATUS_DEFAULT
    );

    debug_last_key = key;
    debug_last_command = command;

    /*
     * Prima trama subito alla pressione, poi una trama ogni
     * 500 ms (inizio-inizio) finche' il tasto resta premuto.
     * Non c'e' un numero minimo di trame: un tocco breve ne
     * invia una sola.
     */

    for (;;)
    {
        /*
         * Timer0 parte subito prima della trama: il riferimento
         * dei 500 ms e' l'inizio della trasmissione.
         */

        timer0_start_period();

        ir_transmit_frame(frame);

        /*
         * Attende i 500 ms uscendo subito se il tasto e'
         * rilasciato.
         */

        if (timer0_wait_period_or_release(key))
        {
            break;
        }
    }
}

/* =========================================================
   MAIN
   ========================================================= */

void main(void)
{
    uint8_t key;

    /*
     * Inizializzazione
     */

    clock_init();

    gpio_init();

#if !TEST_BATTERY_LED
    ir_pwm_init();
#endif

    timer0_init();

    /*
     * Ciclo principale
     */

    while (1)
    {
        CLRWDT();

        /*
         * PULSANTE DI TEST RA0
         */

#if ENABLE_BUTTON_SCOPE_TEST

        if (PORTAbits.RA0 == 0)
        {
            __delay_ms(KEY_DEBOUNCE_MS);

            if (PORTAbits.RA0 == 0)
            {
                process_button_ir();

                continue;
            }
        }

#endif

        /*
         * TASTIERA 8 x 4
         */

        key = keypad_read_debounced();

        if (key < KEY_COUNT)
        {
#if TEST_BATTERY_LED
            battery_led_session();
#else
            process_key(key);
#endif
        }

        /*
         * Attende il rilascio della tastiera
         */

        keypad_wait_release();

        __delay_ms(30);

        /*
         * Nessun tasto premuto: sleep fino alla prossima
         * pressione.
         */

        sleep_until_key();
    }
}

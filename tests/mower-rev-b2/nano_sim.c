// SPDX-License-Identifier: MIT
// ATmega328P simulator peripheral fixture for scenarios.py.
#include <ctype.h>
#include <simavr/avr_adc.h>
#include <simavr/avr_eeprom.h>
#include <simavr/avr_ioport.h>
#include <simavr/avr_twi.h>
#include <simavr/sim_avr.h>
#include <simavr/sim_elf.h>
#include <simavr/sim_io.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// AVR data-space addresses, including the offset used for I/O registers.
enum { DDRB = 0x24, PORTB = 0x25, ADMUX = 0x7c, TCCR1A = 0x80, OCR1AL = 0x88 };
static elf_firmware_t firmware;
static avr_t *avr;
static int node_mv[] = {770, 950, 2500};
static int button_d = 12;
static int loaded_mv = -1, spike_mv = -1, spike_count = 0;
static int duty_setting(void);
static uint8_t refs_used[3];
static int ack_oled = 1;
static int messages = 0;
static unsigned limit_ms = 0;
static unsigned min_sp = 0xffff;
static uint8_t pins_seen_enabled;
static unsigned errors;

static void twi_callback(avr_irq_t *irq, uint32_t value, void *param) {
  avr_twi_msg_irq_t msg = {.u.v = value};
  if (msg.u.twi.addr != 0x78 || !ack_oled)
    return;
  if (msg.u.twi.msg & (TWI_COND_START | TWI_COND_WRITE)) {
    avr_raise_irq(avr_io_getirq(avr, AVR_IOCTL_TWI_GETIRQ(0), TWI_IRQ_INPUT),
                  avr_twi_irq_msg(TWI_COND_ACK, msg.u.twi.addr, 1));
    messages++;
  }
}

static void adc_callback(avr_irq_t *irq, uint32_t value, void *param) {
  unsigned channel = avr->data[ADMUX] & 0x0f;
  unsigned refs = avr->data[ADMUX] >> 6;
  if (channel < 3)
    refs_used[channel] |= 1 << refs;
  for (int i = 0; i < 3; i++) {
    int mv = (i == 0 && loaded_mv >= 0 && duty_setting() > 0) ? loaded_mv
                                                              : node_mv[i];
    if (i == 0 && channel == 0 && spike_mv >= 0 && duty_setting() > 0 &&
        ++spike_count == 8) {
      mv = spike_mv;
      spike_mv = -1;
    }
    avr_raise_irq(avr_io_getirq(avr, AVR_IOCTL_ADC_GETIRQ, i), mv);
  }
}

static void set_buttons(void) {
  avr_ioport_external_t external = {.name = 'D', .mask = 12, .value = button_d};
  avr_ioctl(avr, AVR_IOCTL_IOPORT_SET_EXTERNAL('D'), &external);
  for (int pin = 2; pin <= 3; pin++)
    avr_raise_irq(avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ('D'), pin),
                  !!(button_d & (1 << pin)));
}

static void run_ms(unsigned duration) {
  avr_cycle_count_t end = avr->cycle + 16000ULL * duration;
  while (avr->cycle < end) {
    if (avr_run(avr) == cpu_Crashed || avr->state == cpu_Done) {
      fprintf(stderr, "CPU halted at PC=%x\n", avr->pc);
      exit(4);
    }
    unsigned sp = avr->data[R_SPL] + (avr->data[R_SPH] << 8);
    if (sp >= 0x100 && sp < min_sp)
      min_sp = sp;
    if ((avr->data[DDRB] & 2) &&
        ((avr->data[PORTB] & 2) || (avr->data[TCCR1A] & 0xc0)))
      pins_seen_enabled = 1;
  }
  limit_ms += duration;
}

static uint16_t symbol_address(const char *name) {
  for (unsigned i = 0; i < firmware.symbolcount; i++) {
    if (strcmp(firmware.symbol[i]->symbol, name) == 0)
      return firmware.symbol[i]->addr & 0xffffu;
  }
  fprintf(stderr, "Symbol missing: %s\n", name);
  exit(5);
}

static uint32_t ram_value(unsigned address, int len) {
  uint32_t v = 0;
  if (len < 1 || len > 4 || address + len > avr->ramend + 1u)
    exit(6);
  for (int i = 0; i < len; i++)
    v |= (uint32_t)avr->data[address + i] << (8 * i);
  return v;
}

static int duty_setting(void) {
  if (!(avr->data[DDRB] & 2))
    return -1; // high impedance reset
  if (avr->data[TCCR1A] & 0x80)
    return avr->data[OCR1AL];
  return (avr->data[PORTB] & 2) ? 255 : 0;
}

static void power_up(void) {
  avr = avr_make_mcu_by_name("atmega328p");
  avr_init(avr);
  avr->frequency = 16000000;
  avr->avcc = avr->vcc = avr->aref = 5000;
  avr_load_firmware(avr, &firmware);
  avr_irq_register_notify(
      avr_io_getirq(avr, AVR_IOCTL_TWI_GETIRQ(0), TWI_IRQ_OUTPUT), twi_callback,
      NULL);
  avr_irq_register_notify(
      avr_io_getirq(avr, AVR_IOCTL_ADC_GETIRQ, ADC_IRQ_OUT_TRIGGER),
      adc_callback, NULL);
  set_buttons();
}

static void power_cycle(void) {
  uint8_t image[1024];
  avr_eeprom_desc_t desc = {.ee = image, .offset = 0, .size = sizeof(image)};
  avr_ioctl(avr, AVR_IOCTL_EEPROM_GET, &desc);
  avr_terminate(avr);
  power_up();
  avr_ioctl(avr, AVR_IOCTL_EEPROM_SET, &desc);
  pins_seen_enabled = 0;
}

int main(int argc, char **argv) {
  if (argc != 2 || elf_read_firmware(argv[1], &firmware) != 0)
    return 2;
  power_up();
  char line[256], name[128];
  int a, b, c, d;
  while (fgets(line, sizeof(line), stdin)) {
    if (line[0] == '#' || isspace((unsigned char)line[0]))
      continue;
    if (sscanf(line, "run %d", &a) == 1) {
      if (a < 0)
        return 3;
      run_ms(a);
    } else if (sscanf(line, "spike %d", &a) == 1) {
      spike_count = 0;
      spike_mv = a;
    } else if (sscanf(line, "loaded %d", &a) == 1)
      loaded_mv = a;
    else if (sscanf(line, "adc %d %d %d", &a, &b, &c) == 3) {
      node_mv[0] = a;
      node_mv[1] = b;
      node_mv[2] = c;
    } else if (sscanf(line, "buttons %d %d", &a, &b) == 2) {
      button_d = (a ? 0 : 4) | (b ? 0 : 8);
      set_buttons();
    } else if (sscanf(line, "oled %d", &a) == 1)
      ack_oled = a;
    else if (sscanf(line, "eput %d %d", &a, &b) == 2) {
      if (a < 0 || a >= 1024 || b < 0 || b > 255)
        return 3;
      uint8_t v = b;
      avr_eeprom_desc_t desc = {.ee = &v, .offset = a, .size = 1};
      avr_ioctl(avr, AVR_IOCTL_EEPROM_SET, &desc);
    } else if (sscanf(line, "peek %127s %d %d", name, &a, &b) == 3) {
      uint32_t v = ram_value(symbol_address(name) + a, b);
      printf("%s+%d=%u (%08x)\n", name, a, v, v);
    } else if (sscanf(line, "assert %127s %d %d %d", name, &a, &b, &c) == 4) {
      uint32_t v = ram_value(symbol_address(name) + a, b);
      if (v != (uint32_t)c) {
        errors++;
        printf("FAIL ");
      } else
        printf("PASS ");
      printf("%s+%d %u expected %d\n", name, a, v, c);
    } else if (sscanf(line, "write %127s %d %d %d", name, &a, &b, &c) == 4) {
      unsigned address = symbol_address(name) + a;
      if (b < 1 || b > 4 || address + b > avr->ramend + 1u)
        return 6;
      for (int i = 0; i < b; i++)
        avr->data[address + i] = ((uint32_t)c >> (8 * i));
    } else if (sscanf(line, "range %127s %d %d %d %d", name, &a, &b, &c, &d) ==
               5) {
      uint32_t v = ram_value(symbol_address(name) + a, b);
      if (v < (uint32_t)c || v > (uint32_t)d) {
        errors++;
        printf("FAIL ");
      } else
        printf("PASS ");
      printf("%s+%d %u in [%d,%d]\n", name, a, v, c, d);
    } else if (sscanf(line, "refs %d %d", &a, &b) == 2) {
      if (a < 0 || a > 2)
        return 5;
      if (refs_used[a] != b) {
        errors++;
        printf("FAIL ");
      } else
        printf("PASS ");
      printf("A%d references mask 0x%x expected 0x%x\n", a, refs_used[a], b);
    } else if (sscanf(line, "expect-duty %d %d", &a, &b) == 2) {
      int val = duty_setting();
      if (val < a || val > b) {
        errors++;
        printf("FAIL ");
      } else
        printf("PASS ");
      printf("D9 duty %d in [%d,%d] at %u ms\n", val, a, b, limit_ms);
    } else if (!strncmp(line, "expect-off", 10)) {
      if (pins_seen_enabled) {
        errors++;
        printf("FAIL ");
      } else
        printf("PASS ");
      printf("D9 continuously disabled through %u ms\n", limit_ms);
    } else if (!strncmp(line, "start-off", 9))
      pins_seen_enabled = 0;
    else if (!strncmp(line, "reset", 5))
      power_cycle();
    else if (!strncmp(line, "status", 6)) {
      printf("t=%u ms PC=%x D9=%d minSP=0x%x I2C ACKs=%d\n", limit_ms, avr->pc,
             duty_setting(), min_sp, messages);
    } else {
      fprintf(stderr, "Unrecognized command %s", line);
      return 3;
    }
  }
  return errors ? 1 : 0;
}

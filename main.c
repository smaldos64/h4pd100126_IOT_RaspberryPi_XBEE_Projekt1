#define _POSIX_C_SOURCE 200809L
#define _DEFAULT_SOURCE

#include <errno.h>
#include <fcntl.h>
#include <gpiod.h>
#include <signal.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#define GPIO_CHIP_PATH "/dev/gpiochip0"
#define GPIO_PIN32_BLINK 12U   /* Fysisk pin 32 = GPIO12 (1 Hz blink) */
#define GPIO_PIN31_XBEE  6U    /* Fysisk pin 31 = GPIO6  ('1' = ON, '0' = OFF) */

#define XBEE_SERIAL_PORT "/dev/ttyUSB0"
#define XBEE_BAUD B9600
#define RX_BUF_SIZE 256U

#define TIMER_SIG SIGRTMIN

static volatile sig_atomic_t g_timer_tick = 0;
static volatile sig_atomic_t g_serial_rx_ready = 0;
static volatile sig_atomic_t g_running = 1;

static volatile unsigned char g_rx_buf[RX_BUF_SIZE];
static volatile sig_atomic_t g_rx_head = 0;
static volatile sig_atomic_t g_rx_tail = 0;
static int g_serial_fd = -1;

static void rx_buf_push(unsigned char ch) {
    sig_atomic_t next_head = (sig_atomic_t)((g_rx_head + 1) % (int)RX_BUF_SIZE);
    if (next_head != g_rx_tail) {
        g_rx_buf[g_rx_head] = ch;
        g_rx_head = next_head;
    }
}

static bool rx_buf_pop(unsigned char *out_ch) {
    if (g_rx_tail == g_rx_head) {
        return false;
    }
    *out_ch = g_rx_buf[g_rx_tail];
    g_rx_tail = (sig_atomic_t)((g_rx_tail + 1) % (int)RX_BUF_SIZE);
    return true;
}

/* Timer-interrupt handler (1 Hz) */
static void timer_isr(int sig, siginfo_t *info, void *ucontext) {
    (void)sig;
    (void)info;
    (void)ucontext;
    g_timer_tick = 1;
}

/* Serial SIGIO interrupt handler: traekker alle tilgaengelige bytes ved interrupt */
static void serial_sigio_isr(int sig, siginfo_t *info, void *ucontext) {
    (void)sig;
    (void)info;
    (void)ucontext;

    if (g_serial_fd < 0) {
        return;
    }

    unsigned char tmp[64];
    for (;;) {
        ssize_t n = read(g_serial_fd, tmp, sizeof(tmp));
        if (n > 0) {
            for (ssize_t i = 0; i < n; ++i) {
                rx_buf_push(tmp[i]);
            }
            g_serial_rx_ready = 1;
        } else if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            break;
        } else if (n < 0 && errno == EINTR) {
            continue;
        } else {
            break;
        }
    }
}

static void stop_handler(int sig) {
    (void)sig;
    g_running = 0;
}

/* Central display-funktion: opdaterer tekst ved statusaendringer */
static void display_status(const char *line1, const char *line2) {
    printf("[DISPLAY] %-28s | %-28s\n", line1, line2);
    fflush(stdout);
}

static struct gpiod_line_request *request_output_pins(const char *chip_path,
                                                      unsigned int pin32,
                                                      enum gpiod_line_value val32,
                                                      unsigned int pin31,
                                                      enum gpiod_line_value val31,
                                                      const char *consumer) {
    struct gpiod_chip *chip = gpiod_chip_open(chip_path);
    if (!chip) {
        fprintf(stderr, "Kunne ikke aabne %s: %s\n", chip_path, strerror(errno));
        return NULL;
    }

    struct gpiod_line_settings *set32 = gpiod_line_settings_new();
    struct gpiod_line_settings *set31 = gpiod_line_settings_new();
    struct gpiod_line_config *line_cfg = gpiod_line_config_new();
    struct gpiod_request_config *req_cfg = gpiod_request_config_new();

    if (!set32 || !set31 || !line_cfg || !req_cfg) {
        if (req_cfg) gpiod_request_config_free(req_cfg);
        if (line_cfg) gpiod_line_config_free(line_cfg);
        if (set31) gpiod_line_settings_free(set31);
        if (set32) gpiod_line_settings_free(set32);
        gpiod_chip_close(chip);
        return NULL;
    }

    gpiod_line_settings_set_direction(set32, GPIOD_LINE_DIRECTION_OUTPUT);
    gpiod_line_settings_set_output_value(set32, val32);

    gpiod_line_settings_set_direction(set31, GPIOD_LINE_DIRECTION_OUTPUT);
    gpiod_line_settings_set_output_value(set31, val31);

    if (gpiod_line_config_add_line_settings(line_cfg, &pin32, 1, set32) != 0 ||
        gpiod_line_config_add_line_settings(line_cfg, &pin31, 1, set31) != 0) {
        gpiod_request_config_free(req_cfg);
        gpiod_line_config_free(line_cfg);
        gpiod_line_settings_free(set31);
        gpiod_line_settings_free(set32);
        gpiod_chip_close(chip);
        return NULL;
    }

    if (consumer) {
        gpiod_request_config_set_consumer(req_cfg, consumer);
    }

    struct gpiod_line_request *request = gpiod_chip_request_lines(chip, req_cfg, line_cfg);
    if (!request) {
        fprintf(stderr, "Kunne ikke reservere GPIO %u og %u: %s\n",
                pin32, pin31, strerror(errno));
    }

    gpiod_request_config_free(req_cfg);
    gpiod_line_config_free(line_cfg);
    gpiod_line_settings_free(set31);
    gpiod_line_settings_free(set32);
    gpiod_chip_close(chip);

    return request;
}

static int setup_xbee_serial_interrupt(const char *device_path, speed_t baud) {
    int fd = open(device_path, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        fprintf(stderr, "Kunne ikke aabne serielport %s: %s\n", device_path, strerror(errno));
        return -1;
    }

    struct termios tty;
    memset(&tty, 0, sizeof(tty));
    if (tcgetattr(fd, &tty) != 0) {
        perror("tcgetattr");
        close(fd);
        return -1;
    }

    cfmakeraw(&tty);
    cfsetispeed(&tty, baud);
    cfsetospeed(&tty, baud);

    tty.c_cflag |= (CLOCAL | CREAD | CS8);
    tty.c_cflag &= ~(PARENB | CSTOPB | CRTSCTS);
    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 0;

    if (tcsetattr(fd, TCSANOW, &tty) != 0) {
        perror("tcsetattr");
        close(fd);
        return -1;
    }

    tcflush(fd, TCIFLUSH);

    /* Aktiver asynkron SIGIO-interrupt paa fd */
    if (fcntl(fd, F_SETOWN, getpid()) < 0) {
        perror("fcntl F_SETOWN");
        close(fd);
        return -1;
    }

    int flags = fcntl(fd, F_GETFL);
    if (flags < 0 || fcntl(fd, F_SETFL, flags | O_ASYNC | O_NONBLOCK) < 0) {
        perror("fcntl F_SETFL O_ASYNC");
        close(fd);
        return -1;
    }

    g_serial_fd = fd;
    return fd;
}

static int setup_signals(void) {
    struct sigaction sa_timer;
    memset(&sa_timer, 0, sizeof(sa_timer));
    sa_timer.sa_sigaction = timer_isr;
    sa_timer.sa_flags = SA_SIGINFO | SA_RESTART;
    sigemptyset(&sa_timer.sa_mask);

    if (sigaction(TIMER_SIG, &sa_timer, NULL) != 0) {
        perror("sigaction (TIMER_SIG)");
        return -1;
    }

    struct sigaction sa_io;
    memset(&sa_io, 0, sizeof(sa_io));
    sa_io.sa_sigaction = serial_sigio_isr;
    sa_io.sa_flags = SA_SIGINFO | SA_RESTART;
    sigemptyset(&sa_io.sa_mask);

    if (sigaction(SIGIO, &sa_io, NULL) != 0) {
        perror("sigaction (SIGIO)");
        return -1;
    }

    struct sigaction sa_stop;
    memset(&sa_stop, 0, sizeof(sa_stop));
    sa_stop.sa_handler = stop_handler;
    sa_stop.sa_flags = 0;
    sigemptyset(&sa_stop.sa_mask);

    if (sigaction(SIGINT, &sa_stop, NULL) != 0 || sigaction(SIGTERM, &sa_stop, NULL) != 0) {
        perror("sigaction (SIGINT/SIGTERM)");
        return -1;
    }

    return 0;
}

static int setup_1hz_timer(timer_t *timer_id) {
    struct sigevent sev;
    memset(&sev, 0, sizeof(sev));
    sev.sigev_notify = SIGEV_SIGNAL;
    sev.sigev_signo = TIMER_SIG;
    sev.sigev_value.sival_ptr = timer_id;

    if (timer_create(CLOCK_MONOTONIC, &sev, timer_id) != 0) {
        perror("timer_create");
        return -1;
    }

    struct itimerspec its;
    memset(&its, 0, sizeof(its));
    its.it_value.tv_sec = 1;
    its.it_value.tv_nsec = 0;
    its.it_interval.tv_sec = 1;
    its.it_interval.tv_nsec = 0;

    if (timer_settime(*timer_id, 0, &its, NULL) != 0) {
        perror("timer_settime");
        timer_delete(*timer_id);
        return -1;
    }

    return 0;
}

int main(void) {
    enum gpiod_line_value val32 = GPIOD_LINE_VALUE_INACTIVE;
    enum gpiod_line_value val31 = GPIOD_LINE_VALUE_INACTIVE;

    struct gpiod_line_request *request = request_output_pins(
        GPIO_CHIP_PATH,
        GPIO_PIN32_BLINK, val32,
        GPIO_PIN31_XBEE, val31,
        "rp5-p32-blink-p31-xbee");
    if (!request) {
        return EXIT_FAILURE;
    }

    if (setup_signals() != 0) {
        gpiod_line_request_release(request);
        return EXIT_FAILURE;
    }

    if (setup_xbee_serial_interrupt(XBEE_SERIAL_PORT, XBEE_BAUD) < 0) {
        gpiod_line_request_release(request);
        return EXIT_FAILURE;
    }

    timer_t timer_id;
     if (setup_1hz_timer(&timer_id) != 0) {
        close(g_serial_fd);
        g_serial_fd = -1;
        gpiod_line_request_release(request);
        return EXIT_FAILURE;
    }

    char line1[64] = "P32(GPIO12): LAV (1Hz)";
    char line2[64] = "P31(GPIO6): SLUKKET (XBee)";
    display_status(line1, line2);

    sigset_t wait_mask;
    sigemptyset(&wait_mask);

    while (g_running) {
        sigsuspend(&wait_mask);

        bool updated = false;

        if (g_timer_tick) {
            g_timer_tick = 0;
            val32 = (val32 == GPIOD_LINE_VALUE_ACTIVE)
                        ? GPIOD_LINE_VALUE_INACTIVE
                        : GPIOD_LINE_VALUE_ACTIVE;

            if (gpiod_line_request_set_value(request, GPIO_PIN32_BLINK, val32) != 0) {
                fprintf(stderr, "Fejl ved skrivning til GPIO %u: %s\n",
                        GPIO_PIN32_BLINK, strerror(errno));
                break;
            }

            snprintf(line1, sizeof(line1), "P32(GPIO12): %s",
                     (val32 == GPIOD_LINE_VALUE_ACTIVE) ? "HOEJ (1)" : "LAV (0)");
            updated = true;
        }

        if (g_serial_rx_ready) {
            g_serial_rx_ready = 0;
            unsigned char ch = 0;
            while (rx_buf_pop(&ch)) {
                if (ch == '1') {
                    val31 = GPIOD_LINE_VALUE_ACTIVE;
                    gpiod_line_request_set_value(request, GPIO_PIN31_XBEE, val31);
                    snprintf(line2, sizeof(line2), "P31(GPIO6): TAENDT ('1')");
                    updated = true;
                } else if (ch == '0') {
                    val31 = GPIOD_LINE_VALUE_INACTIVE;
                    gpiod_line_request_set_value(request, GPIO_PIN31_XBEE, val31);
                    snprintf(line2, sizeof(line2), "P31(GPIO6): SLUKKET ('0')");
                    updated = true;
                }
            }
        }

        if (updated) {
            display_status(line1, line2);
        }
    }

    display_status("AFSLUTTER...", "Slukker GPIO12 & GPIO6");
    gpiod_line_request_set_value(request, GPIO_PIN32_BLINK, GPIOD_LINE_VALUE_INACTIVE);
    gpiod_line_request_set_value(request, GPIO_PIN31_XBEE, GPIOD_LINE_VALUE_INACTIVE);
    timer_delete(timer_id);
    if (g_serial_fd >= 0) {
        close(g_serial_fd);
        g_serial_fd = -1;
    }
    gpiod_line_request_release(request);

    return EXIT_SUCCESS;
}
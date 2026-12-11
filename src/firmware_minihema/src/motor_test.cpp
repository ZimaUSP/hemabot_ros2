extern "C" {
  #include "firmware_minihema/KeyesDriver.h"
  #include "firmware_minihema/motor_encoder.h"
}

#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
#include <wiringPi.h>

// Flag global para permitir parada segura com Ctrl+C
static volatile std::sig_atomic_t g_running = 1;

void handleSigint(int) {
    g_running = false;
}

// Para os motores e imprime o estado final dos encoders antes de sair
void safeShutdown(int x, int y) {
    set_motor_duties(0.0, 0.0);
    printf("\n[SHUTDOWN] Motores parados.\n");
    printf("[SHUTDOWN] Encoder esquerdo: %d | Encoder direito: %d\n", x, y);
}

// Executa um teste de movimento por uma duração, reportando velocidade
// estimada via encoder antes/depois (pulsos por segundo)
// Duties are signed fractions in [-1, 1] (see set_motor_duties)
void runMotorTest(double leftDuty, double rightDuty, int durationMs, const char *label) {
    int xBefore = 0, yBefore = 0;
    int xAfter = 0, yAfter = 0;

    read_encoder_values(&xBefore, &yBefore);

    printf("\n[TEST] %s -> set_motor_duties(%.2f, %.2f) por %d ms\n",
           label, leftDuty, rightDuty, durationMs);

    set_motor_duties(leftDuty, rightDuty);

    // Delay interrompível em pedaços de 100ms, para reagir ao Ctrl+C rapidamente
    int elapsed = 0;
    while (elapsed < durationMs && g_running) {
        delay(100);
        elapsed += 100;
    }

    set_motor_duties(0.0, 0.0);
    delay(200); // pequena pausa para o motor parar antes de ler o encoder

    read_encoder_values(&xAfter, &yAfter);

    int deltaLeft  = xAfter - xBefore;
    int deltaRight = yAfter - yBefore;
    double pulsesPerSecLeft  = deltaLeft  / (durationMs / 1000.0);
    double pulsesPerSecRight = deltaRight / (durationMs / 1000.0);

    printf("[RESULT] Encoder esquerdo: %d -> %d (delta %d, %.1f pulsos/s)\n",
           xBefore, xAfter, deltaLeft, pulsesPerSecLeft);
    printf("[RESULT] Encoder direito:  %d -> %d (delta %d, %.1f pulsos/s)\n",
           yBefore, yAfter, deltaRight, pulsesPerSecRight);
}

bool initializeMotorsAndEncoders() {
    // Configura GPIO usando numeração BCM
    if (wiringPiSetupGpio() == -1) {
        fprintf(stderr, "[ERRO] Falha ao inicializar wiringPi.\n");
        return false;
    }

    Motor_Init();

    pinMode(LEFT_WHL_ENC_D0, INPUT);
    pinMode(RIGHT_WHL_ENC_D0, INPUT);

    pullUpDnControl(LEFT_WHL_ENC_D0, PUD_UP);
    pullUpDnControl(RIGHT_WHL_ENC_D0, PUD_UP);

    if (wiringPiISR(LEFT_WHL_ENC_D0, INT_EDGE_FALLING, add_left_wheel) != 0 ||
        wiringPiISR(RIGHT_WHL_ENC_D0, INT_EDGE_FALLING, add_right_wheel) != 0) {
        set_motor_duties(0.0, 0.0);
        fprintf(stderr, "[ERRO] Falha ao registrar as interrupções dos encoders.\n");
        return false;
    }
    return true;
}

// micros() shares its clock with the interrupt timestamps in motor_encoder.c.
bool recordStep(FILE *csv, int step, int leftPct, int rightPct, unsigned int durationMs) {
    if (!g_running) return false;

    printf("[COLETA] Etapa %d | PWM esquerdo %+d%% | PWM direito %+d%%\n", step, leftPct, rightPct);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(durationMs);
    const unsigned int startUs = micros();
    set_motor_duties(leftPct / 100.0, rightPct / 100.0);

    while (g_running) {
        int leftTicks, rightTicks;
        unsigned int leftPulseUs, rightPulseUs;
        read_encoder_snapshot(&leftTicks, &leftPulseUs, &rightTicks, &rightPulseUs);
        const unsigned int nowUs = micros();
        if (fprintf(csv, "%u,%d,%u,%u,%d,%d,%d,%u,%d,%u\n", nowUs, step, startUs, durationMs,
                    leftPct, rightPct, leftTicks, leftPulseUs, rightTicks, rightPulseUs) < 0 ||
            fflush(csv) != 0) {
            perror("[ERRO] Falha ao escrever o CSV");
            return false;
        }
        if (std::chrono::steady_clock::now() >= deadline) return true;
        delay(10);
    }
    return false;
}

bool recordCalibration(FILE *csv, const std::vector<int> &levels) {
    constexpr unsigned int kDwellMs = 4000;
    constexpr unsigned int kRestMs = 2000;
    int step = 0;

    for (bool left : {true, false}) {
        for (int sign : {1, -1}) {
            if (!recordStep(csv, step++, 0, 0, kRestMs)) return false;

            int leftTicks, rightTicks;
            unsigned int leftPulseUs, rightPulseUs;
            read_encoder_snapshot(&leftTicks, &leftPulseUs, &rightTicks, &rightPulseUs);
            const unsigned int nowUs = micros();
            if ((leftPulseUs != 0 && nowUs - leftPulseUs < 250000) ||
                (rightPulseUs != 0 && nowUs - rightPulseUs < 250000)) {
                fprintf(stderr, "[ERRO] Ainda há pulsos durante o repouso. Coleta interrompida.\n");
                return false;
            }

            for (int level : levels) {
                if (!recordStep(csv, step++, left ? sign * level : 0, left ? 0 : sign * level,
                                kDwellMs)) return false;
            }
        }
    }
    return recordStep(csv, step, 0, 0, kRestMs);
}

void printUsage(const char *program) {
    printf("Uso: %s [--calibrate ARQUIVO.csv PWM%% PWM%% PWM%% ...]\n", program);
    printf("Informe 3 a 10 valores inteiros crescentes de PWM (1 a 100). "
           "O teste aciona uma roda por vez, em ambos os sentidos.\n");
}

int main(int argc, char **argv) {
    if (argc == 2 && strcmp(argv[1], "--help") == 0) {
        printUsage(argv[0]);
        return EXIT_SUCCESS;
    }
    signal(SIGINT, handleSigint);
    signal(SIGTERM, handleSigint);

    if (argc > 1) {
        if (argc < 6 || argc > 13 || strcmp(argv[1], "--calibrate") != 0) {
            printUsage(argv[0]);
            return EXIT_FAILURE;
        }
        std::vector<int> levels;
        long previous = 0;
        for (int i = 3; i < argc; ++i) {
            char *end;
            const long value = strtol(argv[i], &end, 10);
            if (*end != '\0' || value <= previous || value > 100) {
                fprintf(stderr, "[ERRO] Valores de PWM devem ser inteiros e crescentes entre 1 e 100.\n");
                return EXIT_FAILURE;
            }
            levels.push_back(static_cast<int>(value));
            previous = value;
        }

        FILE *csv = fopen(argv[2], "wx");
        if (!csv) {
            perror("[ERRO] Falha ao criar um novo CSV");
            return EXIT_FAILURE;
        }
        const bool ready = fputs("t_us,step,step_start_us,duration_ms,left_pwm_pct,right_pwm_pct,"
                                 "left_ticks,left_pulse_us,right_ticks,right_pulse_us\n", csv) >= 0 &&
                           fflush(csv) == 0;
        const bool initialized = ready && g_running && initializeMotorsAndEncoders();
        const bool complete = initialized && recordCalibration(csv, levels);
        if (initialized) set_motor_duties(0.0, 0.0);
        const bool closed = fclose(csv) == 0;
        if (!complete || !closed || !g_running) {
            fprintf(stderr, "[ERRO] Coleta incompleta em %s.\n", argv[2]);
            return EXIT_FAILURE;
        }
        printf("[COLETA] CSV salvo em %s\n", argv[2]);
        return EXIT_SUCCESS;
    }

    if (!g_running || !initializeMotorsAndEncoders()) return EXIT_FAILURE;

    printf("=== Teste de motores e encoders iniciado (Ctrl+C para parar) ===\n");

    // Bateria de testes: frente, ré, giro no eixo, e parada
    const int kTestDurationMs = 3000;

    if (g_running) runMotorTest(0.4,  0.4,  kTestDurationMs, "Frente");
    if (g_running) runMotorTest(0.0,  0.0,  1000,            "Parada");
    if (g_running) runMotorTest(-1.0, -1.0, kTestDurationMs, "Ré");
    if (g_running) runMotorTest(0.0,  0.0,  1000,            "Parada");
    if (g_running) runMotorTest(1.0,  -1.0, kTestDurationMs, "Giro horário");
    if (g_running) runMotorTest(-1.0, 1.0,  kTestDurationMs, "Giro anti-horário");

    int xFinal = 0, yFinal = 0;
    read_encoder_values(&xFinal, &yFinal);
    safeShutdown(xFinal, yFinal);

    printf("=== Teste finalizado ===\n");
    return EXIT_SUCCESS;

}

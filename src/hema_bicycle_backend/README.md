# hema_bicycle_backend

Esqueleto testável do acionamento brushless com drivers de bicicleta. A classe implementa:

- throttle limitado por calibração independente de cada roda;
- timeout de comando e parada segura;
- supervisão dos sinais Hall;
- inversão não bloqueante: throttle zero, confirmação de parada, troca de Reverse e acomodação;
- falha segura quando a roda não para, o Hall desaparece ou a camada de I/O falha.

`BicycleIo` é deliberadamente abstrata. Este pacote não contém GPIO, PWM, wiringPi nem um plugin
`ros2_control`. Com `calibration_validated=false`, `configure()` recusa a ativação antes de chamar
a camada de I/O. Os valores elétricos reais continuam pendentes no `robot_config.yaml`.

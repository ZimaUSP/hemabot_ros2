# hema_hardware

Adaptador `ros2_control::SystemInterface` entre o controlador diferencial e os backends Hema.

`backend=bicycle_fake` simula posição e velocidade das duas rodas em memória e não abre GPIO/PWM.
`backend=bicycle_analog` usa a API GPIO v2 do Linux, PWM por `/sys/class/pwm` e contagem Hall.
O modo físico exige `arm_hardware=true`, `calibration_validated=true` e todos os parâmetros de
calibração; não há defaults para frequência, curva de throttle ou sentido das rodas.

O plugin exportado é `hema_hardware/DifferentialDriveHardware`. O mapeamento extraído da PCB e
as pendências que não aparecem de forma única nas fontes estão em `config/` e `docs/PHYSICAL_IO.md`.

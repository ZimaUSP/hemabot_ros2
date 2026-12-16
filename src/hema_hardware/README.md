# hema_hardware

Adaptador `ros2_control::SystemInterface` entre o controlador diferencial e os backends Hema.

Nesta etapa somente `backend=bicycle_fake` é aceito. Essa I/O falsa simula posição e velocidade
das duas rodas em memória e não importa bibliotecas de GPIO/PWM. `backend=bicycle_analog` é
recusado durante `on_init()`, portanto este pacote ainda não aciona o Hemazão físico.

O plugin exportado é `hema_hardware/DifferentialDriveHardware`. A implementação real exigirá um
novo provedor de `BicycleIo`, calibrações elétricas completas e ensaios progressivos no robô.

"""Use the installed keyboard stop, accepting release only after chat confirmation."""
import importlib.util
from pathlib import Path

base = Path(__file__).resolve().parent
installed = Path.home() / "hemabot_ros2/install/minihema_launch/lib/minihema_launch/parada_teclado.py"
spec = importlib.util.spec_from_file_location("installed_keyboard_stop", installed)
keyboard_stop = importlib.util.module_from_spec(spec)
spec.loader.exec_module(keyboard_stop)
original_next_state = keyboard_stop.next_state


def confirmed_next_state(stopped, key):
    if not (base / "release_enabled").exists():
        if key.lower() == "r":
            print("\rAguarde a pergunta de prontidao no chat. Liberacao ainda bloqueada.", flush=True)
        return True
    return original_next_state(stopped, key)


keyboard_stop.next_state = confirmed_next_state
print("A tecla r somente sera aceita depois da confirmacao no chat.", flush=True)
keyboard_stop.main()

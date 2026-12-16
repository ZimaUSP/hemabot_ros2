# roda parada_teclado num terminal virtual: argv = pares tempo:tecla ; 'K' = mata o programa
import pty,os,sys,time,signal,select
pid,fd=pty.fork()
if pid==0: os.execvp('ros2',['ros2','run','minihema_launch','parada_teclado.py'])
t0=time.time(); ev=[(float(a.split(':')[0]),a.split(':')[1]) for a in sys.argv[1:]]
while ev or time.time()-t0<float(os.environ.get('DUR','40')):
    if ev and time.time()-t0>=ev[0][0]:
        k=ev.pop(0)[1]
        if k=='K': os.system("pkill -KILL -f lib/minihema_launch/parada_teclado.py"); break
        os.write(fd,k.encode())
    if select.select([fd],[],[],.05)[0]:
        try: os.read(fd,4096)
        except OSError: break
try: os.kill(pid,signal.SIGINT)
except OSError: pass

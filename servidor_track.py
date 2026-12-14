from xmlrpc.server import SimpleXMLRPCServer

NO_ORDER = -1.0e9

target_pos_mm = None
has_new_target = False
shutdown_requested = False
shutdown_done = False

def set_target_pos(pos):
    global target_pos_mm, has_new_target
    target_pos_mm = float(pos)
    has_new_target = True
    print(f"Nueva posición objetivo: {target_pos_mm} mm")
    return True

def consume_target_pos():
    """Versión antigua: lista mixta [bool, float]. Da error de tipos en URScript."""
    global target_pos_mm, has_new_target
    if has_new_target and target_pos_mm is not None:
        val = float(target_pos_mm)
        has_new_target = False
        return [True, val]
    return [False, 0.0]

def consume_target_pos_f():
    """Devuelve la posición (float) si hay orden nueva; si no, NO_ORDER."""
    global target_pos_mm, has_new_target
    if has_new_target and target_pos_mm is not None:
        has_new_target = False
        return float(target_pos_mm)
    return NO_ORDER

def request_shutdown():
    global shutdown_requested, shutdown_done
    shutdown_requested = True
    shutdown_done = False
    print("Apagado de cinta solicitado")
    return True

def consume_shutdown():
    global shutdown_requested
    if shutdown_requested:
        shutdown_requested = False
        return True
    return False

def confirm_shutdown():
    global shutdown_done
    shutdown_done = True
    print("Robot confirma: servo desactivado")
    return True

def is_shutdown_done():
    return shutdown_done


server = SimpleXMLRPCServer(("0.0.0.0", 8000), allow_none=True)
server.register_function(set_target_pos, "set_target_pos")
server.register_function(consume_target_pos, "consume_target_pos")
server.register_function(consume_target_pos_f, "consume_target_pos_f")
server.register_function(request_shutdown, "request_shutdown")
server.register_function(consume_shutdown, "consume_shutdown")
server.register_function(confirm_shutdown, "confirm_shutdown")
server.register_function(is_shutdown_done, "is_shutdown_done")

print("Servidor XML-RPC escuchando en puerto 8000 (sin movimiento inicial)...")
server.serve_forever()
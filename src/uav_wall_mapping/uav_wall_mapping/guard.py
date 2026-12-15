#!/usr/bin/env python3
"""Callbacks que no tiran el nodo. Python puro (sin rclpy) para poder probarlo.

En rclpy una excepción adentro de un callback de suscripción, timer o
servicio sale por `executor.spin()` y termina el proceso. Con el dron en el
aire eso es lo peor que puede pasar: `mission_node` deja de mandar setpoints
(PX4 sale de OFFBOARD a su failsafe) o `mapper_node` deja de publicar
sectores (la misión se queda ciega). Un mensaje malformado de un driver o un
bug en un caso raro no puede valer eso.

`GuardedNodeMixin` reemplaza `create_subscription`, `create_timer` y
`create_service` para que todo callback registrado quede envuelto: la
excepción se registra (con la traza la primera vez, después contada y
limitada a una línea cada 5 s por callback) y el ejecutor sigue. Los servicios
responden `success = False` con el error en vez de colgar al cliente.

Carriles (`lane()` + `spin_lanes()`): reemplazo de `MultiThreadedExecutor` +
`MutuallyExclusiveCallbackGroup`. El ejecutor multihilo de rclpy gasta ~85 %
de un núcleo sólo en despachar /clock y un tópico de 250 Hz (medido 2026-12);
un `SingleThreadedExecutor` por hilo hace lo mismo con ~5 % cada uno. Cada
carril es un nodo auxiliar con su propio ejecutor de un hilo: lo que antes
era un grupo mutuamente excluyente (p. ej. la extracción de paredes) sigue
corriendo aparte y sin bloquear al resto.
"""

import threading
import time
import traceback


class CallbackGuard:
    """Cuenta y registra las excepciones de un callback sin dejarlas pasar."""

    def __init__(self, what, log_error, period=5.0, clock=time.monotonic):
        self.what = what
        self._log_error = log_error
        self.period = float(period)
        self._clock = clock
        self.errors = 0
        self._last_log = -float('inf')
        self._suppressed = 0
        self._lock = threading.Lock()

    def report(self, exc):
        with self._lock:
            self.errors += 1
            now = self._clock()
            first = self.errors == 1
            if not first and now - self._last_log < self.period:
                self._suppressed += 1
                return
            suppressed, self._suppressed = self._suppressed, 0
            self._last_log = now
        if first:
            detail = ''.join(traceback.format_exception(type(exc), exc, exc.__traceback__))
            self._log_error(f'excepción en {self.what} (se descarta y se sigue): {exc!r}\n{detail}')
        else:
            extra = f' (+{suppressed} más sin mostrar)' if suppressed else ''
            self._log_error(f'excepción en {self.what}: {exc!r}; {self.errors} en total{extra}')

    def wrap(self, fn, service=False):
        def guarded(*args):
            try:
                return fn(*args)
            except Exception as exc:  # noqa: BLE001 - es justamente el propósito
                self.report(exc)
                if service and len(args) >= 2:
                    response = args[1]
                    if hasattr(response, 'success'):
                        response.success = False
                    if hasattr(response, 'message'):
                        response.message = f'error interno: {exc!r}'
                    return response
                return None
        guarded.__wrapped__ = fn
        return guarded


class Lane:
    """Carril de callbacks: un nodo auxiliar que gira en su propio hilo (ver `spin_lanes`)."""

    def __init__(self, name, node):
        self.name = name
        self.node = node


class GuardedNodeMixin:
    """Mezclar ANTES de `rclpy.node.Node`: `class MiNodo(GuardedNodeMixin, Node)`."""

    def lane(self, name):
        """Un carril nuevo, para pasar como `callback_group=` (en lugar de un
        `MutuallyExclusiveCallbackGroup`). Los callbacks de un carril corren de a
        uno, en paralelo con los del nodo principal y los de otros carriles.

        Ojo: el carril no recibe los argumentos del launch, así que un
        `remappings=` del nodo NO se aplica a lo que se crea en un carril. Los
        tópicos se cambian por parámetro (como ya hacen todos los nodos)."""
        from rclpy.node import Node
        from rclpy.parameter import Parameter
        try:
            sim = bool(self.get_parameter('use_sim_time').value)
        except Exception:  # noqa: BLE001 - sin el parámetro: reloj del sistema
            sim = False
        node = Node(f'{self.get_name()}_{name}',
                    namespace=getattr(self, 'get_namespace', lambda: '/')(),
                    # Sin los argumentos del launch: `-r __node:=...` le pondría el
                    # mismo nombre que al principal. Los parámetros quedan en el principal.
                    use_global_arguments=False,
                    start_parameter_services=False,
                    parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, sim)])
        lane = Lane(name, node)
        self.__dict__.setdefault('_lanes', []).append(lane)
        return lane

    def lanes(self):
        return list(self.__dict__.get('_lanes', []))

    @staticmethod
    def _lane_target(kwargs):
        group = kwargs.get('callback_group')
        if isinstance(group, Lane):
            del kwargs['callback_group']
            return group.node
        return None

    def _guard_log(self, text):
        try:
            self.get_logger().error(text)
        except Exception:  # noqa: BLE001 - el logger no puede ser otra fuente de caídas
            pass

    def _make_guard(self, what):
        guards = self.__dict__.setdefault('_callback_guards', {})
        guard = CallbackGuard(what, self._guard_log)
        guards[f'{what}#{len(guards)}'] = guard
        return guard

    def callback_errors(self):
        """{callback: excepciones atrapadas} (para diagnóstico y pruebas)."""
        return {k: g.errors for k, g in self.__dict__.get('_callback_guards', {}).items()}

    def create_subscription(self, msg_type, topic, callback, *args, **kwargs):
        guard = self._make_guard(f'la suscripción a {topic}')
        target = self._lane_target(kwargs)
        create = target.create_subscription if target else super().create_subscription
        return create(msg_type, topic, guard.wrap(callback), *args, **kwargs)

    def create_timer(self, timer_period_sec, callback, *args, **kwargs):
        name = getattr(callback, '__name__', 'timer')
        guard = self._make_guard(f'el timer {name}')
        target = self._lane_target(kwargs)
        create = target.create_timer if target else super().create_timer
        return create(timer_period_sec, guard.wrap(callback), *args, **kwargs)

    def create_service(self, srv_type, srv_name, callback, *args, **kwargs):
        guard = self._make_guard(f'el servicio {srv_name}')
        target = self._lane_target(kwargs)
        create = target.create_service if target else super().create_service
        return create(srv_type, srv_name, guard.wrap(callback, service=True), *args, **kwargs)

    def create_client(self, srv_type, srv_name, *args, **kwargs):
        target = self._lane_target(kwargs)
        create = target.create_client if target else super().create_client
        return create(srv_type, srv_name, *args, **kwargs)


SPIN_POLL_SEC = 0.1


def spin_lanes(node, join_timeout=2.0):
    """Gira `node` (en este hilo) y cada carril suyo (un hilo cada uno), todos
    con `SingleThreadedExecutor`. Reemplaza a `MultiThreadedExecutor.spin()`.

    Sale como salía aquel: con la excepción de `spin` (Ctrl-C,
    `ExternalShutdownException`). Si un carril se cae por algo que no es un
    callback (esos los ataja el guard), se corta todo y se relanza su
    excepción: un nodo a medias no puede seguir como si nada.
    """
    import threading as _threading
    from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor

    main = SingleThreadedExecutor()
    main.add_node(node)
    failures = []
    runs = []

    def log_thread(name):
        # El número de hilo del sistema: `top -H -p <pid>` da la CPU de cada carril.
        try:
            node.get_logger().info(f'carril {name}: hilo {_threading.get_native_id()}')
        except Exception:  # noqa: BLE001
            pass

    def run(lane, executor):
        log_thread(lane.name)
        try:
            executor.spin()
        except ExternalShutdownException:
            pass
        except BaseException as exc:  # noqa: BLE001 - se relanza en el hilo principal
            failures.append(exc)
            try:
                node.get_logger().error(f'el carril {lane.name} se cayó: {exc!r}')
            except Exception:  # noqa: BLE001
                pass

    for lane in getattr(node, 'lanes', lambda: [])():
        executor = SingleThreadedExecutor()
        executor.add_node(lane.node)
        thread = _threading.Thread(target=run, args=(lane, executor),
                                   name=f'carril-{lane.name}', daemon=True)
        runs.append((lane, executor, thread))
        thread.start()
    if runs:
        log_thread('principal')
    try:
        # spin_once con tope y no spin(): sin los manejadores de señales de
        # rclpy (mission_node), Ctrl-C sólo se atiende cuando el hilo vuelve a
        # Python; con spin() podía quedar esperando en rcl_wait.
        while main.context.ok() and not failures:
            main.spin_once(timeout_sec=SPIN_POLL_SEC)
        if failures:
            raise failures[0]
    finally:
        for lane, executor, thread in runs:
            executor.shutdown(timeout_sec=0.0)
        for lane, executor, thread in runs:
            thread.join(join_timeout)
            try:
                lane.node.destroy_node()
            except Exception:  # noqa: BLE001
                pass
        main.shutdown(timeout_sec=0.0)

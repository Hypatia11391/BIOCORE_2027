from typing import override
import io, threading
from code import InteractiveConsole

from src.network_server.network_server import NetworkServer


class _CallbackWriter(io.TextIOBase):
    def __init__(self, callback):
        self.callback = callback

    def write(self, code_obj):
        if code_obj:
            self.callback(code_obj)
        return len(code_obj)
    
    def flush(self):
        pass


class DashboardInteractiveConsole(InteractiveConsole):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.outputs = []
        NetworkServer.getInstance().set_string_list('interactiveConsoleOutput', self.outputs)
    
    @override
    def write(self, data):
        self.outputs.append(data)
        NetworkServer.getInstance().set_string_list('interactiveConsoleOutput', self.outputs)
    
    @override
    def raw_input(self, prompt=''):
        self.write(prompt)
        return NetworkServer.getInstance().read_interative_console_data()
    
    @override
    def runcode(self, code_obj):
        stream = _CallbackWriter(self.write)
        with (contextlib.redirect_stdout(stream), contextlib.redirect_stderr(stream)):
            try:
                super().runcode(code_obj)
            except SystemExit:
                self.write("SystemExit: console cannot be exited manually")


def start_interactive_console(*args, **kwargs):
    console = DashboardInteractiveConsole(*args, **kwargs)
    
    def f():
        console.interact()
    
    thread = threading.Thread(target=f, daemon=True)
    thread.start()
    return console, thread

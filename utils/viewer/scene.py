"""Shared lifecycle and configuration for optional Viser scenes."""


class ViserScene:
    def __init__(self, *, host, port=0, label="Agent scene"):
        import viser

        self.server = viser.ViserServer(host=host, port=port, label=label, verbose=False)
        self.server.gui.configure_theme(dark_mode=True, show_logo=False, show_share_button=False)
        self.server.scene.set_up_direction("+z")

    def close(self):
        self.server.stop()

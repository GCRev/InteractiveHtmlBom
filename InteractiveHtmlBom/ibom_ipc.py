#!/usr/bin/env python3
"""Interactive HTML BOM - KiCad 11+ IPC Plugin Entrypoint"""
from __future__ import absolute_import

import os
import sys
import tempfile
import traceback

# Set IPC mode before importing InteractiveHtmlBom package
os.environ['INTERACTIVE_HTML_BOM_IPC_MODE'] = '1'

# Add ../ to the path
# Works if this script is executed without installing the module
script_dir = os.path.dirname(os.path.abspath(os.path.realpath(__file__)))
parent_dir = os.path.dirname(script_dir)
sys.path.insert(0, parent_dir)

# Pretend we are part of a module
# Avoids: ImportError: attempted relative import with no known parent package
__package__ = os.path.basename(script_dir)
__import__(__package__)


def _follow_system_theme():
    """Follow the system dark/light theme; wxMSW needs to be asked."""
    import wx
    enable = getattr(wx.App, "MSWEnableDarkMode", None)
    if enable is not None:
        try:
            enable(wx.GetApp())
        except Exception:
            pass


def _write_crash_log(text):
    """Best-effort write of a crash traceback to a log file in the temp
    directory (the only diagnostic channel besides the MessageBox itself,
    which disappears once dismissed). Returns the path, or None if writing
    failed for any reason (never raises)."""
    try:
        path = os.path.join(tempfile.gettempdir(),
                            'interactive_html_bom_ipc_error.log')
        with open(path, 'a', encoding='utf-8') as f:
            f.write(text)
            f.write('\n' + ('-' * 70) + '\n')
        return path
    except Exception:
        return None


def main():
    """Main entrypoint for the KiCad 11 IPC plugin."""
    import wx
    from pathlib import Path

    # Create wx.App early - needed for Logger() to work
    app = wx.App(False)
    _follow_system_theme()

    try:
        # Import after wx.App is set up. Relative imports: PCM extracts
        # plugins/* to 3rdparty/plugins/<identifier with '.' -> '_'>/, which
        # for this plugin is org_openscopeproject_InteractiveHtmlBom, not
        # InteractiveHtmlBom -- there is no top-level InteractiveHtmlBom
        # module to import absolutely. Relative imports work because
        # __package__/__import__(__package__) above already imported this
        # directory as a package under whatever name it actually has.
        from .version import version
        from .core.config import Config
        from .core import ibom
        from .errors import ParsingException

        # Connect to KiCad via IPC. `kipy` is imported here, inside the
        # try, rather than at module/function top level: on Windows the
        # plugin runs under pythonw (no console), so an import failure
        # outside any try would kill the process with no UI at all instead
        # of surfacing through the error-reporting paths below.
        try:
            from kipy import KiCad
            # kipy's default 2000 ms RPC timeout is too short for the heavy
            # batched calls this plugin makes on real boards (GetItems for
            # footprints/zones, one GetTextAsShapes covering all board
            # text) -- any of these can exceed 2 s on a board of a few
            # thousand parts or with large pours, and a timeout there
            # surfaces as a bare ConnectionError.
            kicad = KiCad(timeout_ms=60000)
            board = kicad.get_board()
        except Exception as e:
            logger = ibom.Logger()
            logger.error(f'Failed to connect to KiCad: {str(e)}')
            return 1

        # Get the board file path
        proj = board.get_project()
        board_path = Path(proj.path) / board.name

        # When board.name is empty (board never saved), `Path(proj.path)
        # / ''` is just the project directory, which exists -- so
        # board_path.exists() alone can't detect an unsaved board
        # (final-review #15); also require a plain file.
        if not board.name or not board_path.is_file():
            logger = ibom.Logger()
            logger.error(f'Board file not saved or not found: {board_path}')
            return 1

        # Create logger and config
        logger = ibom.Logger()
        config = Config(version, str(proj.path))

        # Get current variant if available
        try:
            # Try to get current variant from a later task's module
            from .ecad.kicad_ipc_wire import get_current_variant
            config.kicad_variant = get_current_variant(kicad, board)
        except (ImportError, Exception):
            # If variant module doesn't exist or fails, use empty string
            config.kicad_variant = ''

        # Lazily import IpcParser (defined in a later task)
        from .ecad.kicad_ipc import IpcParser

        # Create parser and run dialog
        parser = IpcParser(str(board_path), config, logger, board)

        try:
            ibom.run_with_dialog(parser, config, logger)
        except ParsingException as e:
            logger.error(str(e))
            return 3

        return 0

    except Exception:
        # Final fallback error display. This is the only diagnostic
        # channel available for the user's first manual run (no console
        # under pythonw), so show the full traceback rather than just
        # str(e), and also persist it to a log file since the MessageBox
        # itself disappears once dismissed.
        tb = traceback.format_exc()
        log_path = _write_crash_log(tb)
        message = 'Interactive BOM plugin failed:\n\n%s' % tb
        if log_path:
            message += '\nFull traceback also written to: %s' % log_path
        wx.MessageBox(message, 'Error', wx.OK | wx.ICON_ERROR)
        return 1
    finally:
        del app


if __name__ == '__main__':
    sys.exit(main())

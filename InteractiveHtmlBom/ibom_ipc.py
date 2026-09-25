#!/usr/bin/env python3
"""Interactive HTML BOM - KiCad 11+ IPC Plugin Entrypoint"""
from __future__ import absolute_import

import os
import sys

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


def main():
    """Main entrypoint for the KiCad 11 IPC plugin."""
    import wx
    from kipy import KiCad
    from pathlib import Path

    # Create wx.App early - needed for Logger() to work
    app = wx.App(False)
    _follow_system_theme()

    try:
        # Import after wx.App is set up
        from InteractiveHtmlBom.version import version
        from InteractiveHtmlBom.core.config import Config
        from InteractiveHtmlBom.core import ibom
        from InteractiveHtmlBom.errors import ParsingException

        # Connect to KiCad via IPC
        try:
            kicad = KiCad()
            board = kicad.get_board()
        except Exception as e:
            logger = ibom.Logger()
            logger.error(f'Failed to connect to KiCad: {str(e)}')
            return 1

        # Get the board file path
        proj = board.get_project()
        board_path = Path(proj.path) / board.name

        if not board_path.exists():
            logger = ibom.Logger()
            logger.error(f'Board file not saved or not found: {board_path}')
            return 1

        # Create logger and config
        logger = ibom.Logger()
        config = Config(version, str(proj.path))

        # Get current variant if available
        try:
            # Try to get current variant from a later task's module
            from InteractiveHtmlBom.ecad.kicad_ipc_wire import get_current_variant
            config.kicad_variant = get_current_variant(kicad, board)
        except (ImportError, Exception):
            # If variant module doesn't exist or fails, use empty string
            config.kicad_variant = ''

        # Lazily import IpcParser (defined in a later task)
        from InteractiveHtmlBom.ecad.kicad_ipc import IpcParser

        # Create parser and run dialog
        parser = IpcParser(str(board_path), config, logger, board)

        try:
            ibom.run_with_dialog(parser, config, logger)
        except ParsingException as e:
            logger.error(str(e))
            return 3

        return 0

    except Exception as e:
        # Final fallback error display
        wx.MessageBox(
            f'Interactive BOM plugin failed: {str(e)}',
            'Error',
            wx.OK | wx.ICON_ERROR
        )
        return 1
    finally:
        del app


if __name__ == '__main__':
    sys.exit(main())

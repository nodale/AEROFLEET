import argparse
import logging

import uvicorn

from .app import create_app
from .config import load_config


def main():
    ap = argparse.ArgumentParser(description="AEROFLEET control server")
    ap.add_argument("--config", help="path to fleet.yaml (default: repo root)")
    ap.add_argument("--mode", choices=["mock", "tello"], help="override the mode in fleet.yaml")
    ap.add_argument("--host")
    ap.add_argument("--port", type=int)
    a = ap.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s")
    cfg = load_config(a.config)
    if a.mode:
        cfg.mode = a.mode
    uvicorn.run(create_app(cfg), host=a.host or cfg.host, port=a.port or cfg.port, log_level="info")


if __name__ == "__main__":
    main()

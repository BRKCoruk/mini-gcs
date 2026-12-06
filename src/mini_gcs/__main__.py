from __future__ import annotations

import argparse

import uvicorn


def main() -> None:
    """Run the Mini GCS web server via Uvicorn."""
    parser = argparse.ArgumentParser(description="Mini Ground Control Station")
    parser.add_argument("--host", default="127.0.0.1", help="Bind host (default: 127.0.0.1)")
    parser.add_argument("--port", type=int, default=8000, help="Bind port (default: 8000)")
    args = parser.parse_args()

    uvicorn.run("mini_gcs.server.app:app", host=args.host, port=args.port)


if __name__ == "__main__":
    main()

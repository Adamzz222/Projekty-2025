"""Independent precision landing companion process; never arms or selects LAND."""

from gepard_landing.bridge import main


if __name__ == "__main__":
    raise SystemExit(main())

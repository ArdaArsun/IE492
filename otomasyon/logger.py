import sys
import logging
from loguru import logger

class InterceptHandler(logging.Handler):
    def emit(self, record):
        try:
            level = logger.level(record.levelname).name
        except ValueError:
            level = record.levelno

        frame, depth = logging.currentframe(), 2
        while frame.f_code.co_filename == logging.__file__:
            frame = frame.f_back
            depth += 1

        logger.opt(depth=depth, exception=record.exc_info).log(
            level, record.getMessage()
        )

def setup_logging():
    # 1. Intercept standard logging (Root Logger)
    logging.root.handlers = [InterceptHandler()]
    logging.root.setLevel(logging.INFO)

    # 2. Silence specific noisy libraries
    for name in logging.root.manager.loggerDict.keys():
        logging.getLogger(name).handlers = []
        logging.getLogger(name).propagate = True

    # 3. Configure Loguru
    # Remove default sink
    logger.remove()
    
    # Add new colorful sink
    logger.add(
        sys.stdout,
        colorize=True,
        format="<green>{time:HH:mm:ss}</green> | <level>{level: <8}</level> | <cyan>{name}</cyan>:<cyan>{function}</cyan> - <level>{message}</level>",
        level="INFO",
        enqueue=True  # Helpful for multiprocessing/Celery
    )

    for lib in ["uvicorn.access", "httpx"]:
        logging.getLogger(lib).handlers = []
        logging.getLogger(lib).propagate = True

# Run setup
setup_logging()
import time

import rclpy.logging

_LOGGERS = {}
_DEFAULT_THROTTLE_PERIOD = 1.0


def get_package_logger(name):
    if name not in _LOGGERS:
        _LOGGERS[name] = rclpy.logging.get_logger(name)
    return _LOGGERS[name]


class ThrottledLogger:
    def __init__(self, logger, period_sec=None):
        self._logger = logger
        self._period = period_sec if period_sec is not None else _DEFAULT_THROTTLE_PERIOD
        self._last_times = {}

    def _should_log(self, key):
        now = time.monotonic()
        if key not in self._last_times:
            self._last_times[key] = now
            return True
        if now - self._last_times[key] >= self._period:
            self._last_times[key] = now
            return True
        return False

    def warn(self, key, msg, *args, once=False):
        if once and key in self._last_times:
            return
        if self._should_log(key):
            formatted = msg.format(*args) if args else msg
            self._logger.warn(formatted)

    def error(self, key, msg, *args, once=False):
        if once and key in self._last_times:
            return
        if self._should_log(key):
            formatted = msg.format(*args) if args else msg
            self._logger.error(formatted)

    def info(self, key, msg, *args, once=False):
        if once and key in self._last_times:
            return
        if self._should_log(key):
            formatted = msg.format(*args) if args else msg
            self._logger.info(formatted)

    def debug(self, key, msg, *args, once=False):
        if once and key in self._last_times:
            return
        if self._should_log(key):
            formatted = msg.format(*args) if args else msg
            self._logger.debug(formatted)


_throttled_loggers = {}


def get_throttled(logger_or_name, period_sec=None):
    if isinstance(logger_or_name, str):
        logger_or_name = get_package_logger(logger_or_name)
    logger_id = id(logger_or_name)
    if logger_id not in _throttled_loggers:
        _throttled_loggers[logger_id] = ThrottledLogger(logger_or_name, period_sec)
    return _throttled_loggers[logger_id]

import random


class RetryPolicy:
    def __init__(
        self,
        max_retries: int = 3,
        initial_backoff: float = 0.5,
        multiplier: float = 2.0,
        jitter: float = 0.1,
        seed: int = 0,
    ) -> None:
        self.max_retries = max(0, int(max_retries))
        self.initial_backoff = max(0.0, float(initial_backoff))
        self.multiplier = max(1.0, float(multiplier))
        self.jitter = max(0.0, float(jitter))
        self._random = random.Random(int(seed))

    def delay(self, retry_count: int) -> float:
        retry_count = max(0, int(retry_count))
        base = self.initial_backoff * (self.multiplier ** retry_count)
        return max(0.0, base + self._random.uniform(-self.jitter, self.jitter))

    def can_retry(self, retry_count: int) -> bool:
        return int(retry_count) < self.max_retries

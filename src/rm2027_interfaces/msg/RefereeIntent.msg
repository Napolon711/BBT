# Decision -> A RefereeExecutor. A owns validation, SentryCommand generation,
# retry, and referee acknowledgment. Repeated request IDs are idempotent.
uint8 AMMO=1
uint8 HP=2
uint8 REVIVE=3

uint64 request_id
uint8 operation
uint16 amount

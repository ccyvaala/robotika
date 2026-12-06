class IRLineAnalyzer:
    """
    Menganalisis array 5 sensor IR [far_L, L, C, R, far_R] secara murni reaktif
    tanpa mengetahui koordinat lintasan. 1 = garis hitam, 0 = lantai putih.
    """

    def __init__(self, stop_confirm_ticks: int = 14, gap_bridge_ticks: int = 35):
        self.stop_confirm_ticks = stop_confirm_ticks
        self.gap_bridge_ticks = gap_bridge_ticks

        self.last_error = 0.0
        self.line_ticks = 0
        self.passed_start = False
        self.all_black_ticks = 0
        self.lost_ticks = 0
        self.finished = False

    def update(self, ir: list[int]) -> tuple[str, float]:
        if self.finished:
            return ('STOP', 0.0)

        black_count = sum(ir)

        # 1. Area penuh warna hitam (Kotak START, Persimpangan '+', atau Lingkaran STOP)
        if black_count >= 4:
            self.lost_ticks = 0
            if not self.passed_start:
                return ('START', 0.0)

            self.all_black_ticks += 1
            if self.all_black_ticks >= self.stop_confirm_ticks:
                self.finished = True
                return ('STOP', 0.0)

            return ('CROSSING', 0.0)
        else:
            self.all_black_ticks = 0

        # 2. Jalur garis hitam normal (1 sampai 3 sensor aktif)
        if black_count > 0:
            self.lost_ticks = 0
            self.line_ticks += 1
            if self.line_ticks >= 25:
                self.passed_start = True

            # Percabangan belah ketupat simetris -> konsisten belok kiri
            if (ir[1] == 1 and ir[3] == 1 and ir[2] == 0) or (ir[0] == 1 and ir[4] == 1 and ir[2] == 0):
                error = 0.55
            else:
                weights = [2.0, 1.0, 0.0, -1.0, -2.0]
                error = sum(w * v for w, v in zip(weights, ir)) / black_count

            self.last_error = error
            if abs(error) >= 1.5:
                return ('SHARP_TURN', error)
            return ('FOLLOW', error)

        # 3. Semua sensor membaca putih [0, 0, 0, 0, 0]
        self.lost_ticks += 1
        if abs(self.last_error) < 0.35 and self.lost_ticks <= self.gap_bridge_ticks:
            # Celah garis putus-putus (- - - -)
            return ('GAP', 0.0)

        return ('SEARCH', self.last_error)

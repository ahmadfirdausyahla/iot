lanjut eksekusi ini 

(Catatan: pada .env saat ini IOT_DRIVER=mock, yang berarti MonitoringController::telemetry() membaca status suhu/berat dari driver mock dan status motor/pemanas/timer dari tabel sensor_readings yang diisi oleh ESP32. Jika ingin menggunakan driver HTTP sepenuhnya di produksi, sesuaikan IOT_DRIVER pada .env.)

bikinin agar .env nya sesuai dengan web app nya
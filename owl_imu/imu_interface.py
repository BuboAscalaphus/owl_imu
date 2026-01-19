import smbus2
import struct
import time
import math

class LSM6DSOInterface:
    """
    Driver Hardware per LSM6DSO via I2C.
    """
    def __init__(self, bus_id, address):
        self.bus_id = bus_id
        self.address = address
        self.bus = None
        
        # Registri LSM6DSO
        self.CTRL1_XL = 0x10  # Accel Config
        self.CTRL2_G  = 0x11  # Gyro Config
        self.OUTX_L_G = 0x22  # Inizio dati (Gyro start)

        # Fattori di scala (Default +/- 2g e 250dps)
        self.accel_scale = (0.061 / 1000.0) * 9.80665
        self.gyro_scale = (8.75 / 1000.0) * (math.pi / 180.0)

    def connect(self):
        try:
            # Qui usiamo il bus_id passato dal nodo (es. 1 o 7)
            self.bus = smbus2.SMBus(self.bus_id)
            
            # Setup: Accel 417Hz, Gyro 417Hz (High Performance)
            self.bus.write_byte_data(self.address, self.CTRL1_XL, 0x60)
            self.bus.write_byte_data(self.address, self.CTRL2_G, 0x60)
            
            # Non usiamo print qui, lasceremo che sia il nodo a loggare il successo
            # ma possiamo lanciare eccezioni se fallisce
            time.sleep(0.5) 
            
        except Exception as e:
            raise ConnectionError(f"Impossibile connettersi a LSM6DSO (Bus {self.bus_id}, Addr {hex(self.address)}): {e}")

    def read_data(self):
        if self.bus is None:
            return None, None, None, None, None, None, time.time()

        try:
            timestamp = time.time()
            # Lettura Burst: 12 byte (6 Gyro + 6 Accel) partendo da 0x22
            data = self.bus.read_i2c_block_data(self.address, self.OUTX_L_G, 12)
            
            # Unpack Little Endian (<) 6 short (h)
            gx_raw, gy_raw, gz_raw, ax_raw, ay_raw, az_raw = struct.unpack('<hhhhhh', bytearray(data))

            # Conversione
            ax = ax_raw * self.accel_scale
            ay = ay_raw * self.accel_scale
            az = az_raw * self.accel_scale
            
            gx = gx_raw * self.gyro_scale
            gy = gy_raw * self.gyro_scale
            gz = gz_raw * self.gyro_scale

            return ax, ay, az, gx, gy, gz, timestamp

        except Exception as e:
            # In produzione meglio gestire l'errore o rilanciarlo
            print(f"[IMU DRIVER ERROR] {e}")
            return None, None, None, None, None, None, time.time()

    def close(self):
        if self.bus:
            self.bus.close()
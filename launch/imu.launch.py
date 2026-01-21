import os
from launch import LaunchDescription
from launch_ros.actions import Node
import smbus2

def is_imu_present(bus_id, address):
    """
    Controlla se c'è una IMU LSM6DSO leggendo il registro WHO_AM_I (0x0F).
    """
    try:
        bus = smbus2.SMBus(bus_id)
    except Exception as e:
        return False

    try:
        who_am_i = bus.read_byte_data(address, 0x0F)
        bus.close()
        
        print(f"[IMU Discovery] Bus {bus_id} Addr {hex(address)} -> WHO_AM_I: {hex(who_am_i)}")
        return True
    except OSError:
        # Nessuna risposta dal sensore
        bus.close()
        return False
    except Exception:
        bus.close()
        return False

def generate_launch_description():
    # === CONFIGURAZIONE ===
    BUSES_TO_SCAN = [1, 7, 0]    # Ordine di priorità
    IMU_CANDIDATE_ADDRS = [0x6b, 0x6a] # Indirizzi tipici (6b è il tuo)
    IMPL_PATH = 'owl_imu.imu_interface:LSM6DSOInterface'

    nodes_to_launch = []
    imu_found = False

    print(f"[IMU Discovery] Inizio ricerca IMU su bus {BUSES_TO_SCAN}...")

    for bus_id in BUSES_TO_SCAN:
        if imu_found: break

        for addr in IMU_CANDIDATE_ADDRS:
            # Usiamo la nuova funzione di controllo specifica
            if is_imu_present(bus_id, addr):
                print(f" -> [SUCCESS] Trovata IMU a {hex(addr)} su BUS {bus_id}")
                
                nodes_to_launch.append(
                    Node(
                        package='owl_imu',
                        executable='imu_node',
                        name='imu_node',
                        output='screen',
                        parameters=[{
                            'i2c_bus': bus_id,
                            'i2c_address': addr,
                            'interface_impl': IMPL_PATH,
                            'frequency': 50.0,
                            'frame_id': 'imu_link',
                        }]
                    )
                )
                imu_found = True
                break 

    if not imu_found:
        print(f" [WARN] IMU LSM6DSO non trovata. Controllare cavi o permessi.")

    return LaunchDescription(nodes_to_launch)
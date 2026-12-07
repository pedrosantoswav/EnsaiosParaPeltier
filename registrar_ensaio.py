
import serial
from datetime import datetime

# python registrar_ensaio.py

# =====================================================
# CONFIGURACOES
# =====================================================

PORTA = "COM5"
BAUDRATE = 115200

ARQUIVO = "ensaio.txt"

# =====================================================
# CONEXAO SERIAL
# =====================================================

ser = serial.Serial(PORTA, BAUDRATE, timeout=2)

print("Registro iniciado. Pressione Ctrl+C para encerrar.")

try:
    with open(ARQUIVO, "w", encoding="utf-8") as arquivo:

        # Cabecalho CSV
        arquivo.write(
            "Data_Hora,Tempo_ms,Temperatura_C,"
            "Setpoint_C,Erro_C,Tensao_V,Duty_Percent\n"
        )

        while True:

            linha = ser.readline().decode(
                "utf-8", errors="ignore"
            ).strip()

            # =========================================
            # REGISTRO DAS MEDICOES
            # =========================================

            if linha.startswith("DATA,"):

                dados = linha.split(",")

                # Verifica quantidade de campos
                if len(dados) != 7:
                    continue

                tempo_ms = dados[1]
                temperatura = dados[2]
                setpoint = dados[3]
                erro = dados[4]
                tensao = dados[5]
                duty = dados[6]

                data_hora = datetime.now().isoformat(
                    timespec="milliseconds"
                )

                registro = (
                    f"{data_hora},"
                    f"{tempo_ms},"
                    f"{temperatura},"
                    f"{setpoint},"
                    f"{erro},"
                    f"{tensao},"
                    f"{duty}\n"
                )

                arquivo.write(registro)
                arquivo.flush()

                print(registro.strip())

            # =========================================
            # REGISTRO DOS EVENTOS
            # =========================================

            elif linha.startswith("EVENTO,"):

                evento = linha.split(",")

                data_hora = datetime.now().isoformat(
                    timespec="milliseconds"
                )

                print(
                    f"EVENTO REGISTRADO: {data_hora} | {linha}"
                )

                # Eventos em arquivo separado
                with open(
                    "eventos_ensaio.txt",
                    "a",
                    encoding="utf-8"
                ) as eventos:

                    eventos.write(
                        f"{data_hora},{linha}\n"
                    )

except KeyboardInterrupt:
    print("\nEnsaio finalizado.")

finally:
    ser.close()

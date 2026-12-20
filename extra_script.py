Import("env")

# to build date str
import datetime
date = datetime.datetime.now()
date = date.strftime("%y") + date.strftime("%m") + date.strftime("%d")

# name from env:project
build_name = env['PIOENV']
# Buildnummer (GitHub-Laufnummer, im CI als BUILD_NR gesetzt) in den Dateinamen,
# z. B. Maple_sduino_serial_423wMBusFix-B25_261220.bin; lokal ohne Nummer
import os
build_nr = os.environ.get("BUILD_NR", "").strip()
build_version = "423wMBusFix" + ("-B" + build_nr if build_nr else "") + "_" + date

env.Replace(PROGNAME="%s" % build_name + "_" + "%s" % build_version)

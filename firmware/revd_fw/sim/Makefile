# make -C sim            -> sim        (new robot, ../src/app.c)
# make -C sim sim_mg90s  -> sim_mg90s  (original robot, ../src/app_mg90s.c)
all: sim sim_mg90s
sim_mg90s: sim.c board.h ../src/app_mg90s.c
	gcc -O1 -DAPP_MG90S -std=gnu11 -Wall -Wno-unused-function -Wno-unused-variable -Wno-attributes -I. -o sim_mg90s sim.c -lm
sim: sim.c board.h ../src/app.c
	gcc -O1 -std=gnu11 -Wall -Wno-unused-function -Wno-unused-variable -Wno-attributes -I. -o sim sim.c -lm

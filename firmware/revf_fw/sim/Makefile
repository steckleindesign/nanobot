# make -C sim : build the desk test for both robots and run it
SRC := sim.c ../src/app.c ../src/kin.c ../src/dxlproto.c
CF := -O1 -std=gnu11 -Wall -Wno-misleading-indentation -DSIM -I../inc -I../src
all: sim_walker sim_claw
	./sim_walker
	./sim_claw
sim_walker: $(SRC) ../src/robot_walker.c ../src/robot.h ../inc/hw.h
	gcc $(CF) -DWALKER -DROBOT_NAME='"walker"' -o $@ $(SRC) ../src/robot_walker.c -lm
sim_claw: $(SRC) ../src/robot_claw.c ../src/robot.h ../inc/hw.h
	gcc $(CF) -DROBOT_NAME='"claw"' -o $@ $(SRC) ../src/robot_claw.c -lm

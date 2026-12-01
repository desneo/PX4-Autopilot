px4_add_module(
	MODULE examples__dyt_tg_sim
	MAIN dyt_tg_sim
	SRCS
		DytTgSim.cpp
	DEPENDS
		px4_work_queue
)

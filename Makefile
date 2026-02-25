.PHONY: start simulate snap
start:
	@echo "Starting tryout"
	@${MAKE} simulate & ${MAKE} snap


simulate:
	@echo "Simulate GPS data"
	@python3 python/src/gps_simulator.py

snap:
	@echo "Starting map matching"
	@python3 python/src/main.py


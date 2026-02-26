.PHONY: start simulate snap analyse

start:
	@echo "Starting tryout"
	@$(MAKE) -j2 simulate snap

simulate:
	@echo "Simulate GPS data"
	@python3 python/src/gps_simulator.py

snap:
	@echo "Starting map matching"
	@python3 python/src/main.py

analyse:
	@echo "Start analyse the .jsonl"
	@python3 python/src/anlyse/visualize.py
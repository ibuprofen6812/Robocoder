for line in open("run_log.txt"):
    if line.startswith("RACE") or line.startswith("bars"):
        print(line.strip())
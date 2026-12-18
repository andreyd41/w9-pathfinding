FLAGS = -std=c++17 -Wall
EXE = test
SRC = *.cpp

all: $(EXE)

$(EXE): $(SRC)
	g++ -g $(FLAGS) -o $(EXE) $(SRC)
     
clean:
	rm -rf $(EXE) *.o *.d

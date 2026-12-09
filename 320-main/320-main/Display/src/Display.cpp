#include "Display.h"
#include "DataVisualization.h"
#include <chrono>
#include <sstream>
#include <sys/neutrino.h>
#include <semaphore.h> // WW Include semaphore header

#define radar_shared_memory "will_amir_radar_shared_mem"
#define display_channel_name "will_amir_display"

sem_t* radar_semaphore; // WW Declare the semaphore


Display::Display() : shm_fd(-1), shared_mem(nullptr), display_channel(nullptr), running(false), collisionDetected(false) {}

Display::~Display() {
    shutdownServer();
    if (shared_mem && shared_mem != MAP_FAILED) {
        munmap(shared_mem, sizeof(SharedMemory));
    }
    if (shm_fd != -1) {
        close(shm_fd);
    }
}

bool Display::initializeSharedMemory() {
    // Try to open the shared memory object created by Radar
    const char* shm_name = radar_shared_memory;

    // Retry until shared memory is available
    while (true) {
        //WW
        if (sem_wait(radar_semaphore) == -1) {
            perror("sem_wait");
        return false;
        }
    
        shm_fd = shm_open(shm_name, O_RDONLY, 0666);

        if (shm_fd == -1) {
            sem_post(radar_semaphore);
            std::cerr << "Display: Waiting for shared memory to be created by Radar..." << std::endl;
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
            continue;
        }

        // Map shared memory into process address space
        shared_mem = (SharedMemory*)mmap(NULL, sizeof(SharedMemory), PROT_READ, MAP_SHARED, shm_fd, 0);

        if (shared_mem == MAP_FAILED) {
            perror("Display: mmap failed");
            close(shm_fd);
            shm_fd = -1;
            sem_post(radar_semaphore);
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
            continue;
        }
        //WW
        sem_post(radar_semaphore);

        std::cout << "Display: Shared memory initialized successfully." << std::endl;
        return true;
    }
}

bool Display::startServer() {
    //WW try to open the semaphore created by Radar, when the Display starts, it should wait until the Radar has created the semaphore
    while(true){
        radar_semaphore = sem_open("/will_amir_radar_semaphore", 0);
        if (radar_semaphore == SEM_FAILED) {
            perror("sem_not_open_yet");
            //exit(EXIT_FAILURE);
        }
        else{
            std::cout << "Display: Semaphore opened successfully." << std::endl;
            break;
        }
    }

    if (!initializeSharedMemory()) {
        std::cerr << "Display: Failed to initialize shared memory." << std::endl;
        return false;
    }

    running.store(true);

    // Start the display thread to monitor airspace
    displayThread = std::thread(&Display::monitorAirspace, this);

    // Start the server thread to listen for collision messages
    serverThread = std::thread(&Display::listenForCollisions, this);

    std::cout << "Display: Server started successfully." << std::endl;
    return true;
}

void Display::joinThreads() {
    if (displayThread.joinable()) {
        displayThread.join();
    }
    if (serverThread.joinable()) {
        serverThread.join();
    }
}

void Display::shutdownServer() {
    running.store(false);

    // Detach channel if it was created
    if (display_channel) {
        name_detach(display_channel, 0);
        display_channel = nullptr;
    }

    // Wait for threads to finish
    joinThreads();
}

void Display::monitorAirspace() {
    std::cout << "Display: Monitoring airspace..." << std::endl;

    //WW CREATE AN INSTANCE OF DATA VISUALIZATION
    DataVisualization dataViz;
    
    while (running.load()) {
        if (shared_mem) {
            //WW
            sem_wait(radar_semaphore);

            // Always display aircraft status, even if empty
            std::vector<msg_plane_info> planes;


            if (shared_mem->count > 0 && !shared_mem->is_empty.load()) {
                std::cout << "Display: Reading " << shared_mem->count << " planes from shared memory." << std::endl;
                for (int i = 0; i < shared_mem->count && i < 100; ++i) {  // Boundary check
                    planes.push_back(shared_mem->plane_data[i]);
                }
            } else if (shared_mem->is_empty.load()) {
                std::cout << "Display: Shared memory is empty." << std::endl;
            } else {
                std::cout << "Display: Shared memory count is " << shared_mem->count << " (empty flag: "
                         << shared_mem->is_empty.load() << ")." << std::endl;
            }

            uint64_t LocalTimestamp = shared_mem->timestamp; // Get the timestamp from shared memory
            sem_post(radar_semaphore);

            //WW Display aircraft information
            displayAllInfo(dataViz, planes, lastCollisionPairs, LocalTimestamp);
        }

        // Sleep before next update
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    }

    std::cout << "Display: Monitoring stopped." << std::endl;
}

void Display::listenForCollisions() {
    std::cout << "Display: Starting IPC server for collision notifications..." << std::endl;

    // Create a channel for the display server
    display_channel = name_attach(NULL, display_channel_name, 0);

    if (display_channel == NULL) {
        std::cerr << "Display: Failed to create server channel." << std::endl;
        return;
    }

    std::cout << "Display: IPC server ready on channel: " << display_channel_name << std::endl;
    
    Message_inter_process msg;
    int rcvid;

    while (running.load()) {
        // Receive messages from Computer System
        rcvid = MsgReceive(display_channel->chid, &msg, sizeof(msg), nullptr);

        if (rcvid == -1) {
            // Error or timeout, continue listening
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            continue;
        }
        
        // Check if it's a collision detection message
        if (msg.type == MessageType::COLLISION_DETECTED) {
            constexpr size_t bytesPerPair = 2 * sizeof(int);
            if (msg.dataSize > msg.data.size() ||
                msg.dataSize % bytesPerPair != 0) {
                std::cerr << "WARNING: Invalid collision message size: "
                          << msg.dataSize << " bytes." << std::endl;
            } else {
                const size_t numPairs = msg.dataSize / bytesPerPair;
                std::vector<std::pair<int, int>> collisionPairs;

                for (size_t i = 0; i < numPairs; ++i) {
                    int id1 = 0;
                    int id2 = 0;
                    const size_t offset = i * bytesPerPair;
                    std::memcpy(&id1, msg.data.data() + offset, sizeof(id1));
                    std::memcpy(&id2, msg.data.data() + offset + sizeof(id1),
                                sizeof(id2));

                    if (id1 >= 0 && id2 >= 0) {
                        collisionPairs.emplace_back(id1, id2);
                    } else {
                        std::cerr << "WARNING: Invalid aircraft ID in "
                                     "collision pair: ("
                                  << id1 << ", " << id2 << ")" << std::endl;
                    }
                }

                std::lock_guard<std::mutex> lock(collisionMutex);
                if (!collisionPairs.empty() &&
                    collisionPairs != lastCollisionPairs) {
                    lastCollisionPairs = collisionPairs;
                    collisionDetected.store(true);
                }
            }
        }

        // Reply to sender (placeholder response)
        int reply = 0;
        MsgReply(rcvid, 0, &reply, sizeof(reply));
    }

    std::cout << "Display: IPC server stopped." << std::endl;
}

void Display::displayAircraft(const std::vector<msg_plane_info>& planes) {
    // Clear screen (using ANSI escape code for simplicity)
    //std::cout << "\033[2J\033[H"; // Clear screen and move to top


    std::cout << "\n===========================================\n";
    std::cout << "           AIRCRAFT STATUS DISPLAY\n";
    std::cout << "===========================================\n";

    if (planes.empty()) {
        std::cout << "No aircraft in airspace.\n";
    } else {
        std::cout << std::setw(6) << "ID"
                  << std::setw(15) << "Position X"
                  << std::setw(15) << "Position Y"
                  << std::setw(15) << "Position Z"
                  << std::setw(12) << "Vel X"
                  << std::setw(12) << "Vel Y"
                  << std::setw(12) << "Vel Z\n";
        std::cout << "-------------------------------------------\n";

        for (const auto& plane : planes) {
            std::cout << std::setw(6) << plane.id
                      << std::setw(15) << std::fixed << std::setprecision(2) << plane.PositionX
                      << std::setw(15) << plane.PositionY
                      << std::setw(15) << plane.PositionZ
                      << std::setw(12) << plane.VelocityX
                      << std::setw(12) << plane.VelocityY
                      << std::setw(12) << plane.VelocityZ << "\n";
        }
    }

    std::cout << "===========================================\n";
}

void Display::displayCollisionWarning(const std::vector<std::pair<int, int>>& collisionPairs) {
    // Clear screen to prevent collision warnings from stacking
   // std::cout << "\033[2J\033[H"; // Clear screen and move to top

    std::cout << "\n";
    std::cout << "╔════════════════════════════════════════╗\n";
    std::cout << "║      *** COLLISION WARNING ***          ║\n";
    std::cout << "╚════════════════════════════════════════╝\n";

    for (const auto& pair : collisionPairs) {
        std::cout << ">>> COLLISION DETECTED: Aircraft " << pair.first
                  << " and Aircraft " << pair.second << " <<<\n";
    }

    std::cout << "════════════════════════════════════════\n\n";
}

void Display::displayAllInfo(DataVisualization& dataViz, const std::vector<msg_plane_info>& planes, const std::vector<std::pair<int, int>>& collisionPairs, uint64_t timestamp) {
    // Clear screen (using ANSI escape code for simplicity)
    std::cout << "\033[2J\033[H"; // Clear screen and move to top

    //display 2d top-down view of the airspace
    dataViz.renderTopDownView(planes, timestamp);

    displayAircraft(planes);
    
    std::vector<std::pair<int, int>> collisionPairsToDisplay;
    {
        std::lock_guard<std::mutex> lock(collisionMutex);
        collisionPairsToDisplay = collisionPairs;
    }

    if (!collisionPairsToDisplay.empty()) {
        displayCollisionWarning(collisionPairsToDisplay);
    }
}

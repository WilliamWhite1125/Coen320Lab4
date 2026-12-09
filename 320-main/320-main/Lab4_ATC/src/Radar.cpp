#include "Radar.h"
#include <sys/dispatch.h>
#include <semaphore.h>
#include <stdexcept>

#define Plane "will_amir_plane"
#define Radar_channel_name "will_amir_Radar" //attach point for AirTrafficControl
#define radar_shared_memory "will_amir_radar_shared_mem"

Radar::Radar(uint64_t& tick_counter)
    : tick_counter_ref(tick_counter),
      Radar_channel(nullptr),
      radar_semaphore(nullptr),
      activeBufferIndex(0),
      timer(1, 0),
      sharedMemPtr(nullptr),
      shm_fd(-1),
      stopThreads(false) {
	//WW Initialize the semaphore
    radar_semaphore = sem_open("/will_amir_radar_semaphore", O_CREAT, 0666, 1);
    if (radar_semaphore == SEM_FAILED) {
        perror("sem_open");
        //exit(EXIT_FAILURE);
    }

    clearSharedMemory(); //For future Use
    
    // Start threads for listening to airspace events
    Arrival_Departure = std::thread(&Radar::ListenAirspaceArrivalAndDeparture, this);
    UpdatePosition = std::thread(&Radar::ListenUpdatePosition, this);
    
}

Radar::~Radar() {
    // Join threads to ensure proper cleanup
    shutdown();
    clearSharedMemory();//For future Use */
}

void Radar::shutdown() {
    // Set stop flag and wait for threads to complete
    stopThreads.store(true);

    // If the channel exists, close it properly
    if (Radar_channel) {
        name_detach(Radar_channel, 0);
    }

    if (Arrival_Departure.joinable()) {
        Arrival_Departure.join();
    }
    if (UpdatePosition.joinable()) {
        UpdatePosition.join();
    }
}


// Method to get the current active buffer
std::vector<msg_plane_info>& Radar::getActiveBuffer() {
    return planesInAirspaceData[activeBufferIndex];
}
// Done
//Coen320_Lab4 (Task0): Create channel to be reachable by radar that wants to poll the Airplane
//Radar Channel name should contain your group name
//To choose the channel with concatenating your group name with "Radar"
//Note: It is critical to not interfere with other groups
void Radar::ListenAirspaceArrivalAndDeparture() {
	Radar_channel = name_attach(NULL, Radar_channel_name, 0);
	if (Radar_channel == NULL) {
		std::cerr << "Failed to create channel for Radar" << std::endl;
		exit(EXIT_FAILURE);
	}
	// Simulated listening for aircraft arrivals and departures
    while (!stopThreads.load()) {
        // Replace with IPC
        Message msg;
        int rcvid = MsgReceive(Radar_channel->chid, &msg, sizeof(msg), nullptr); // Replace with actual channel ID
        if (rcvid == -1) {
        	// Silently skip if MsgReceive fails, but no crash happens
        	// std::cerr << "Error receiving airspace message:" << strerror(errno) << std::endl;
        	continue;
        }

        // Reply back to the client
        int msg_ret = msg.planeID;
        MsgReply(rcvid, 0, &msg_ret, sizeof(msg_ret)); // Send plane's ID back to airplane

        switch (msg.type) {
        case MessageType::ENTER_AIRSPACE:
            addPlaneToAirspace(msg);
            break;
        case MessageType::EXIT_AIRSPACE:
            removePlaneFromAirspace(msg.planeID);
            break;
        default:
        	//All other messages dropped
            //std::cerr << "Unknown airspace message type" << std::endl;
        	break;
        }

    }
}

void Radar::ListenUpdatePosition() {

    while (!stopThreads.load()) {
    	timer.waitTimer(); // Wait for the next timer interval before polling again
    	// Only poll airspace if there are planes
        if (!planesInAirspace.empty()) {
            pollAirspace();  // Call pollAirspace() to gather position data
            writeToSharedMemory();  // Write active buffer to shared memory //For future Use
            wasAirspaceEmpty = false;
        } else if (!wasAirspaceEmpty){
        	// Only write empty buffer once after transition to empty
        	writeToSharedMemory();  // Write to shared mem when all planes have left the airspace //For future Use
        	wasAirspaceEmpty = true;  // Set flag to indicate airspace is empty
        } else{
        	//std::cout << "Airspace is empty\n";
        }

    }
}

void Radar::pollAirspace(){

	airspaceMutex.lock();
	// Make a copy of the current planes in airspace to avoid modification during iteration
	std::unordered_set<int> planesToPoll = planesInAirspace;
	airspaceMutex.unlock();

	int inactiveBufferIndex = (activeBufferIndex + 1) % 2;
	std::vector<msg_plane_info>& inactiveBuffer = planesInAirspaceData[inactiveBufferIndex];
	inactiveBuffer.clear();


	//make channel to aircraft
	for (int planeID: planesToPoll){

		airspaceMutex.lock();
		bool isPlaneInAirspace = planesInAirspace.find(planeID) != planesInAirspace.end();
		airspaceMutex.unlock();
		if (isPlaneInAirspace){
			try {
			// Confirm that the plane is still in airspace
				msg_plane_info plane_info = getAircraftData(planeID);
				inactiveBuffer.emplace_back(plane_info);
			} catch (const std::exception& e) {
				// if error to process plane get next id and exception description
				//std::cerr << "Radar: Failed to get plane data " << planeID << ": " << e.what() << "\n";
				continue;
			}
		}


		{
			std::lock_guard<std::mutex> lock(bufferSwitchMutex);
		    activeBufferIndex = inactiveBufferIndex;
		}
	}
}

msg_plane_info Radar::getAircraftData(int id) {

    // Done
	//Coen320_Lab4 (Task0): You need to correct the channel name
	//You may use your group name + plane id

	std::string id_str = Plane+std::to_string(id);  // Convert integer id to string
	const char* ID = id_str.c_str();         // Convert string to const char*
	int plane_channel = name_open(ID, 0);

	if (plane_channel == -1) {
		throw std::runtime_error("Radar: Error occurred while attaching to channel");
	}

	// Prepare a message to request position data
	Message requestMsg;
	requestMsg.type = MessageType::REQUEST_POSITION;
	requestMsg.planeID = id;
	requestMsg.data = NULL;

	// Structure to hold the received position data
	Message receiveMessage;

	// Send the position request to the aircraft and receive the response
	if (MsgSend(plane_channel, &requestMsg, sizeof(requestMsg), &receiveMessage, sizeof(receiveMessage)) == -1) {
		name_close(plane_channel);
		throw std::runtime_error("Radar: Error occurred while sending request message to aircraft");
	}

	msg_plane_info received_info = *static_cast<msg_plane_info*>(receiveMessage.data);

	// Close the communication channel with the aircraft
	name_close(plane_channel);

	return received_info;
}

void Radar::addPlaneToAirspace(Message msg) {
	std::lock_guard<std::mutex> lock(airspaceMutex);
	int plane_data = msg.planeID;
    planesInAirspace.insert(plane_data);
    std::cout << "Plane " << msg.planeID << " added to airspace" << std::endl;
}

void Radar::removePlaneFromAirspace(int planeID) {
	std::lock_guard<std::mutex> lock(airspaceMutex);
	planesInAirspace.erase(planeID);  // Directly remove the integer from the list
	std::cout << "Plane " << planeID << " removed from airspace" << std::endl;
}


void Radar::writeToSharedMemory() {

    // Done
	// COEN320 Lab4_5 Task 2.1
	/*
	You need to implement the shared memory writing process here
	Save SharedMemory structure to shared memory
	Make sure to use mutex to protect the buffer switching process (e.g., bufferSwitchMutex)
	To store aircraft data, use inactiveBuffer which is obtained from getActiveBuffer() method
	Check the code snippet below for reference
	at the end you need to unmap the shared memory and close the file descriptor
	e.g., munmap(<SharedMemory object, shared_mem>, SHARED_MEMORY_SIZE) and close(shm_fd)


	// Get the active buffer based on the current active index
    std::vector<msg_plane_info>& activeBuffer = getActiveBuffer();
    // Get the current timestamp
    shared_mem->timestamp = tick_counter_ref;

	// Check if activeBuffer is empty and set the flag accordingly
	if (activeBuffer.empty()) {
		std::vector<msg_plane_info>& inactiveBuffer = planesInAirspaceData[(activeBufferIndex + 1) % 2];
		if (!inactiveBuffer.empty()){
			shared_mem->is_empty.store(false);
			shared_mem->count = inactiveBuffer.size();
			std::memcpy(shared_mem->plane_data, inactiveBuffer.data(), inactiveBuffer.size() * sizeof(msg_plane_info));
			inactiveBuffer.clear();
		}
		shared_mem->is_empty.store(true);
		shared_mem->count = 0;  // No planes
	} else {
            shared_mem->is_empty.store(false);
            shared_mem->count = activeBuffer.size();
            std::memcpy(shared_mem->plane_data, activeBuffer.data(), activeBuffer.size() * sizeof(msg_plane_info));
            activeBuffer.clear();
        }
	// clean up

	*/
    //WW Use semaphore to ensure exclusive access to shared memory during write
    sem_wait(radar_semaphore);

    const char* shm_name = radar_shared_memory;
    if (shm_fd == -1) {
        // Unlink first to ensure we get a fresh object (even if cleanup ran earlier)
        //shm_unlink(shm_name);  //WW dont unlink here, will be unlinked in destructor

        shm_fd = shm_open(shm_name, O_CREAT | O_RDWR, 0666);
        if (shm_fd == -1) {
            perror("Error: Could not open/create shared memory");
            //WW 
            sem_post(radar_semaphore);
            return;
        }

        if (ftruncate(shm_fd, SHARED_MEMORY_SIZE) == -1) {
            perror("Error: ftruncate failed");
            close(shm_fd);
            shm_fd = -1;
            //WW 
            sem_post(radar_semaphore);
            return;
        }
    }

    if (sharedMemPtr == nullptr || sharedMemPtr == MAP_FAILED) {
        sharedMemPtr = (SharedMemory*)mmap(NULL, SHARED_MEMORY_SIZE,
                                           PROT_READ | PROT_WRITE, MAP_SHARED,
                                           shm_fd, 0);
        if (sharedMemPtr == MAP_FAILED) {
            perror("Error: mmap failed");
            close(shm_fd);
            shm_fd = -1;
            sharedMemPtr = nullptr;
            //WW 
            sem_post(radar_semaphore);
            return;
        }
        std::cout << "Radar: Mapped shared memory." << std::endl;
    }

    std::lock_guard<std::mutex> lock(bufferSwitchMutex);

    // Zero out the entire structure first
    std::memset(sharedMemPtr, 0, sizeof(SharedMemory));

    std::vector<msg_plane_info>& activeBuffer = getActiveBuffer();

    // Initialize with safe defaults
    sharedMemPtr->count = 0;
    sharedMemPtr->is_empty.store(true);
    sharedMemPtr->start = false;
    sharedMemPtr->timestamp = tick_counter_ref;

    // Copy plane data if available
    if (!activeBuffer.empty()) {
        sharedMemPtr->is_empty.store(false);
        sharedMemPtr->count = activeBuffer.size();

        // Bounds check before memcpy
        size_t bytesToCopy = activeBuffer.size() * sizeof(msg_plane_info);
        if (bytesToCopy <= sizeof(sharedMemPtr->plane_data)) {
            std::memcpy(sharedMemPtr->plane_data, activeBuffer.data(), bytesToCopy);
            std::cout << "Radar: Wrote " << activeBuffer.size() << " planes to shared memory." << std::endl;
        } else {
            std::cerr << "Radar: Buffer overflow prevented! Tried to copy "
                      << activeBuffer.size() << " planes." << std::endl;
        }
    } else {
        sharedMemPtr->is_empty.store(true);
        sharedMemPtr->count = 0;
        std::cout << "Radar: No planes to write, shared memory marked empty." << std::endl;
    }
    //WW Release the semaphore after writing to shared memory
    sem_post(radar_semaphore);

}

void Radar::clearSharedMemory() {
    // Done
	// COEN320 Lab4_5 Task 2.2
	// You need to implement the shared memory clearing process here
	// Initialize the shared memory structure to an empty state
	// You need to clear plane_data, count, etc.
	// e.g.
	//std::memset(sharedMemPtr->plane_data, 0, sizeof(sharedMemPtr->plane_data));  // Clear plane data
	//sharedMemPtr->count = 0;  // No planes initially
	//sharedMemPtr->is_empty.store(true);  // Set the is_empty flag to false to not block reader
	// Finally unmap the shared memory and close the file descriptor

    //WW sem_t lock to ensure exclusive access during cleanup
    sem_wait(radar_semaphore);

	const char* shm_name = radar_shared_memory;

    // Unmap existing mapping if any
    if (sharedMemPtr != nullptr && sharedMemPtr != MAP_FAILED) {
        munmap(sharedMemPtr, SHARED_MEMORY_SIZE);
        sharedMemPtr = nullptr;
    }

    // Close existing fd if open
    if (shm_fd != -1) {
        close(shm_fd);
        shm_fd = -1;
    }

    // Unlink the shared memory object - this is the critical step
    // It removes the name from the filesystem so next shm_open creates fresh memory
    if (shm_unlink(shm_name) == -1 && errno != ENOENT) {
        // Only warn if error is not "doesn't exist" (which is expected on first run)
        std::cerr << "Radar: Warning - shm_unlink failed: " << strerror(errno) << std::endl;
    } else {
        std::cout << "Radar: Cleaned up stale shared memory from previous run." << std::endl;
    }

    //WW Release the semaphore after cleanup
    sem_post(radar_semaphore);

}

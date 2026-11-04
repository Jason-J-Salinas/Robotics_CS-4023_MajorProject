import subprocess

def navigate_to(x, y):
    goal = (
        f"{{pose: {{header: {{frame_id: map}}, pose: "
        f"{{position: {{x: {x}, y: {y}, z: 0.0}}, "
        f"orientation: {{x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}}}}}}"
    )

    subprocess.run([
        "ros2", "action", "send_goal",
        "/navigate_to_pose",
        "nav2_msgs/action/NavigateToPose",
        goal,
        "--feedback"
    ])

def main():
    userInput = ""
    while(True):
        userInput = input("Pick a location: (South_Wall, Corridor, Entrance, Center, Cove), or 'exit': \n")
        match userInput:
            case "South_Wall":
                navigate_to(4,14)
            case "Corridor":
                navigate_to(-6.25, 9.7)
            case "Entrance":
                navigate_to(0.25,1.25)
            case "Center":
                navigate_to(2,8.5)
            case "Cove":
                navigate_to(0,9.9)
            case "exit":
                break
            case _:
                print("Unknown, try again")
        


if __name__ == '__main__':
    main()

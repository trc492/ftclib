/*
 * Copyright (c) 2015 Titan Robotics Club (http://www.titanrobotics.com)
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

package ftclib.driverio;

import java.util.ArrayDeque;

import ftclib.robotcore.FtcOpMode;
import trclib.timer.TrcTimer;

/**
 * This class is intended to be inherited by a specific menu class such as FtcChoiceMenu or FtcValueMenu. Therefore,
 * this class cannot be instantiated by itself. It implements a display menu system. It allows you to construct a
 * menu tree structure where a menu is displayed on the Driver Station using the Dashboard class. On a choice menu,
 * the user can press the up and down buttons to change the highlighted choice on the menu and then press enter to
 * select the highlighted choice. On a value menu, the user can press the up and down button to increase or decrease
 * the value and then press enter to select the current value. If the value has a huge range and the user wants to
 * go to a value far away from the current value, it may take a lot of button presses to get to the desired value.
 * In this situation, the user can press the alt-up or alt-down button to increase or decrease the significant digit
 * of the value. For example, pressing up or down buttons will increase or decrease the 1's digit initially. If the
 * user presses the alt-up button once, the significant digit becomes 10's, so pressing up or down buttons will now
 * increase or decrease the 10's digit and so forth. After the enter button is pressed, it will move on to the next
 * menu in the menu tree. Or if the user presses the back button to cancel the menu, it will go back to the previous
 * menu in the menu tree. This is very useful in autonomous allowing the user to select from different autonomous
 * strategies and also select the options for each autonomous strategy. For example, one could have a menu to select
 * between being in the RED alliance or the BLUE alliance. A menu to select the robot starting position. A menu to
 * select the autonomous strategy. A menu to select the delay for starting the strategy etc.
 */
public abstract class FtcMenu
{
    /**
     * This method allows this class to displays the menu on the Driver Station.
     */
    public abstract void displayMenu();

    /**
     * This method allows this class to get the child menu. It is called when the ENTER button is pressed.
     *
     * @return child menu, null if this is the last menu.
     */
    public abstract FtcMenu getChildMenu();

    /**
     * This method allows this class to signal to the subclass that a menu UP button has been pressed so it will
     * perform the necessary operation on it.
     */
    public abstract void menuUp();

    /**
     * This method allows this class to signal to the subclass that a menu DOWN button has been pressed so it will
     * perform the necessary operation on it.
     */
    public abstract void menuDown();

    /**
     * This method allows this class to signal to the subclass that a menu Alt-up button has been pressed
     * so it will perform the necessary operation on it.
     */
    public abstract void menuAltUp();

    /**
     * This method allows this class to signal to the subclass that a menu Alt-down button has been pressed
     * so it will perform the necessary operation on it.
     */
    public abstract void menuAltDown();

    /**
     * The user of this class is required to implement the MenuButtons interface. The methods in this interface
     * allows this class to check for button activities the user made without hard coding what particular buttons
     * are associated with up/down/enter/back. So you can associate the activities with gamepad buttons or even
     * other input devices.
     */
    public interface MenuButtons
    {
        /**
         * This method is called by this class to check if the UP button is pressed.
         *
         * @return true if the UP button is pressed, false otherwise.
         */
        boolean isMenuUpButton();

        /**
         * This method is called by this class to check if the DOWN button is pressed.
         *
         * @return true if the DOWN button is pressed, false otherwise.
         */
        boolean isMenuDownButton();

        /**
         * This method is called by this class to check if the ALT-UP button is pressed.
         *
         * @return true if the ALT-UP button is pressed, false otherwise.
         */
        boolean isMenuAltUpButton();

        /**
         * This method is called by this class to check if the ALT-DOWN button is pressed.
         *
         * @return true if the ALT-DOWN button is pressed, false otherwise.
         */
        boolean isMenuAltDownButton();

        /**
         * This method is called by this class to check if the ENTER button is pressed.
         *
         * @return true if the ENTER button is pressed, false otherwise.
         */
        boolean isMenuEnterButton();

        /**
         * This method is called by this class to check if the BACK button is pressed.
         *
         * @return true if the BACK button is pressed, false otherwise.
         */
        boolean isMenuBackButton();

    }   //interface MenuButtons

    /**
     * This interface is implemented by the caller to determine the child menu at run time, when the ENTER button is
     * pressed, instead of a fixed child menu (e.g. the next menu depends on choices made in earlier menus).
     */
    @FunctionalInterface
    public interface ChildMenuSelector
    {
        /**
         * This method is called when the ENTER button is pressed to determine the next menu to go to.
         *
         * @return child menu to go to, null if this is the last menu.
         */
        FtcMenu selectChildMenu();

    }   //interface ChildMenuSelector

    private static final long LOOP_INTERVAL_MSEC        = 20;       //in msec.

    private static final int MENUBUTTON_BACK            = (1);
    private static final int MENUBUTTON_ENTER           = (1 << 1);
    private static final int MENUBUTTON_UP              = (1 << 2);
    private static final int MENUBUTTON_DOWN            = (1 << 3);
    private static final int MENUBUTTON_ALT_UP          = (1 << 4);
    private static final int MENUBUTTON_ALT_DOWN        = (1 << 5);

    protected final FtcDashboard dashboard;
    private final FtcOpMode opMode;
    private final String menuTitle;
    private final MenuButtons menuButtons;

    private static final ArrayDeque<FtcMenu> menuStack = new ArrayDeque<>();
    private static int prevButtonStates = 0;
    private static FtcMenu currMenu = null;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param menuTitle specifies the title of the menu. The title will be displayed as the first line in the menu.
     * @param menuButtons specifies the object that implements the MenuButtons interface.
     */
    protected FtcMenu(String menuTitle, MenuButtons menuButtons)
    {
        if (menuTitle == null)
        {
            throw new IllegalArgumentException("menuTitle cannot be null.");
        }

        dashboard = FtcDashboard.getInstance();
        opMode = FtcOpMode.getInstance();
        this.menuTitle = menuTitle;
        this.menuButtons = menuButtons;
    }   //FtcMenu

    /**
     * This method returns the title text of this menu.
     *
     * @return title text.
     */
    public String getTitle()
    {
        return menuTitle;
    }   //getTitle

    /**
     * This method sets the current menu to the specified root menu. Typically, this is called in conjunction with
     * the runMenus() method to use the FtcMenu module in a non-blocking environment.
     *
     * @param rootMenu specifies the root menu.
     */
    public static void setRootMenu(FtcMenu rootMenu)
    {
        menuStack.clear();
        currMenu = rootMenu;
    }   //setRootMenu

    /**
     * This method traverses the menu tree from the given root menu displaying each menu and waiting for the user
     * to respond to a menu. After the user responded to a menu, it will go to the next menu in the tree. If the
     * user cancels the menu, it will go back to the menu where it came from. If there is no next menu, the
     * traversal is ended. Note: this is a static method, meaning you can call it without a menu instance. Also note
     * that this is a blocking call so this should not be called in a multitasking robot loop such as in the execution
     * of a state machine. To use the menus in a multitasking environment, you must use the runMenus() method instead.
     *
     * @param rootMenu specifies the root of the menu tree.
     */
    public static void walkMenuTree(FtcMenu rootMenu)
    {
        FtcOpMode opmode = FtcOpMode.getInstance();

        setRootMenu(rootMenu);
        rootMenu.displayMenu();
        while (!runMenus() && !opmode.isStopRequested())
        {
            opmode.sendWatchdogHeartBeat();
            TrcTimer.sleep(LOOP_INTERVAL_MSEC);
        }
    }   //walkMenuTree

    /**
     * This method walks the menu tree in a non-blocking environment. It means this method must be called periodically,
     * so that the caller can perform other tasks if necessary.
     *
     * @return true if the user traverses to the leave node of the menu tree, false if the caller must call this again
     *         in a loop.
     */
    public static boolean runMenus()
    {
        boolean done = false;

        if (currMenu == null)
        {
            done = true;
        }
        else
        {
            int currButtonStates = currMenu.getMenuButtons();
            int changedButtons = currButtonStates^prevButtonStates;
            //
            // Check if any menu buttons changed states.
            //
            if (changedButtons != 0)
            {
                int buttonsPressed = currButtonStates & changedButtons;

                if ((buttonsPressed & MENUBUTTON_BACK) != 0)
                {
                    //
                    // MenuBack is pressed, go back to the menu we came from (the same menu can be reached from
                    // different menus, e.g. shared or dynamically selected child menus). If at root menu, stay on it.
                    //
                    if (!menuStack.isEmpty())
                    {
                        currMenu = menuStack.pop();
                    }
                }
                else if ((buttonsPressed & MENUBUTTON_ENTER) != 0)
                {
                    //
                    // MenuEnter is pressed, goto the child menu and remember where we came from for MenuBack. If
                    // there is none, we are done.
                    //
                    FtcMenu childMenu = currMenu.getChildMenu();
                    if (childMenu != null)
                    {
                        menuStack.push(currMenu);
                    }
                    currMenu = childMenu;
                }
                else if ((buttonsPressed & MENUBUTTON_UP) != 0)
                {
                    currMenu.menuUp();
                }
                else if ((buttonsPressed & MENUBUTTON_DOWN) != 0)
                {
                    currMenu.menuDown();
                }
                else if ((buttonsPressed & MENUBUTTON_ALT_UP) != 0)
                {
                    currMenu.menuAltUp();
                }
                else if ((buttonsPressed & MENUBUTTON_ALT_DOWN) != 0)
                {
                    currMenu.menuAltDown();
                }
                //
                // Refresh the display to update the menu state.
                //
                if (currMenu != null)
                {
                    currMenu.displayMenu();
                }
                else
                {
                    //
                    // We are done with the menus. Let's clear the dashboard.
                    //
                    FtcDashboard.getInstance().clearDisplay();
                }
                prevButtonStates = currButtonStates;
            }
        }

        return done;
    }   //runMenus

    /**
     * This method checks all the menu button states and combine them into an integer, one bit for each button.
     *
     * @return an integer representing the states of all the menu buttons.
     */
    private int getMenuButtons()
    {
        int buttons = 0;

        if (menuButtons != null)
        {
            if (menuButtons.isMenuBackButton()) buttons |= MENUBUTTON_BACK;
            if (menuButtons.isMenuEnterButton()) buttons |= MENUBUTTON_ENTER;
            if (menuButtons.isMenuUpButton()) buttons |= MENUBUTTON_UP;
            if (menuButtons.isMenuDownButton()) buttons |= MENUBUTTON_DOWN;
            if (menuButtons.isMenuAltUpButton()) buttons |= MENUBUTTON_ALT_UP;
            if (menuButtons.isMenuAltDownButton()) buttons |= MENUBUTTON_ALT_DOWN;
        }
        else
        {
            //
            // Caller did not provide MenuButton interface implementation, use our default mapping.
            //
            if (opMode.gamepad1.dpad_left) buttons |= MENUBUTTON_BACK;
            if (opMode.gamepad1.dpad_right) buttons |= MENUBUTTON_ENTER;
            if (opMode.gamepad1.dpad_up) buttons |= MENUBUTTON_UP;
            if (opMode.gamepad1.dpad_down) buttons |= MENUBUTTON_DOWN;
            if (opMode.gamepad1.left_bumper) buttons |= MENUBUTTON_ALT_UP;
            if (opMode.gamepad1.right_bumper) buttons |= MENUBUTTON_ALT_DOWN;
        }

        return buttons;
    }   //getMenuButtons

}   //class FtcMenu

/*
 * Copyright (c) 2016 Titan Robotics Club (http://www.titanrobotics.com)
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

import java.util.ArrayList;

/**
 * This class implements a choice menu where a number of choices are presented to the user. The user can press the
 * UP and DOWN button to navigate the different choices and press the ENTER button to select the choice. The user
 * can also press the BACK button to cancel the menu and go back to the previous menu.
 */
public class FtcChoiceMenu<T> extends FtcMenu
{
    /**
     * This class defines a choice item in a choice menu.
     */
    private class ChoiceItem
    {
        private final String choiceText;
        private final T choiceObject;
        private final ChildMenuSelector childMenuSelector;
        private final FtcMenu childMenu;

        /**
         * Constructor: Creates an instance of the object. A choice has a fixed child menu, a child menu selector or
         * neither (leaf node of the menu tree).
         *
         * @param choiceText specifies the text to be displayed in the choice menu.
         * @param choiceObject specifies the object to be returned if the choice is selected.
         * @param childMenuSelector specifies the method to call to determine the next menu to go to if the choice is
         *        selected, null if the choice has a fixed child menu or none.
         * @param childMenu specifies the next menu to go to if the choice is selected, null if the choice has a child
         *        menu selector or no child menu.
         */
        ChoiceItem(String choiceText, T choiceObject, ChildMenuSelector childMenuSelector, FtcMenu childMenu)
        {
            this.choiceText = choiceText;
            this.choiceObject = choiceObject;
            this.childMenuSelector = childMenuSelector;
            this.childMenu = childMenu;
        }   //ChoiceItem

        /**
         * This method returns the choice text.
         *
         * @return choice text.
         */
        public String getText()
        {
            return choiceText;
        }   //getText;

        /**
         * This method returns the choice object.
         *
         * @return choice object.
         */
        public T getObject()
        {
            return choiceObject;
        }   //getObject

        /**
         * This method returns the child menu. With a child menu selector, it calls the selector to determine it.
         *
         * @return child menu, null if none.
         */
        public FtcMenu getChildMenu()
        {
            return childMenuSelector != null? childMenuSelector.selectChildMenu(): childMenu;
        }   //getChildMenu

        /**
         * This method checks if the choice has a child menu (fixed or selected at run time) without calling the child
         * menu selector.
         *
         * @return true if the choice has a child menu or a child menu selector, false otherwise.
         */
        public boolean hasChildMenu()
        {
            return childMenuSelector != null || childMenu != null;
        }   //hasChildMenu

    }   //class ChoiceItem

    private final ArrayList<ChoiceItem> choiceItems = new ArrayList<>();
    private int currChoice = -1;
    private int firstDisplayedChoice = 0;
    private final int numDashboardLines;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param menuTitle specifies the title of the menu. The title will be displayed as the first line in the menu.
     * @param menuButtons specifies the object that implements the MenuButtons interface.
     */
    public FtcChoiceMenu(String menuTitle, MenuButtons menuButtons)
    {
        super(menuTitle, menuButtons);
        numDashboardLines = dashboard.getNumTextLines();
    }   //FtcChoiceMenu

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param menuTitle specifies the title of the menu. The title will be displayed as the first line in the menu.
     */
    public FtcChoiceMenu(String menuTitle)
    {
        this(menuTitle, null);
    }   //FtcChoiceMenu

    /**
     * This method adds a choice with a child menu selector to the menu. The choices will be displayed in the order
     * of them being added.
     *
     * @param choiceText specifies the choice text that will be displayed on the dashboard.
     * @param choiceObject specifies the object to be returned if the choice is selected.
     * @param defChoice specifies true to set it the default choice, false otherwise.
     * @param childMenuSelector specifies the method to call to determine the next menu to go to when this choice is
     *        selected (called when the ENTER button is pressed).
     */
    public void addChoice(String choiceText, T choiceObject, boolean defChoice, ChildMenuSelector childMenuSelector)
    {
        addChoiceItem(new ChoiceItem(choiceText, choiceObject, childMenuSelector, null), defChoice);
    }   //addChoice

    /**
     * This method adds a choice with a fixed child menu to the menu. The choices will be displayed in the order of
     * them being added. For the last menu (a leaf node in the tree), use addChoice(choiceText, choiceObject,
     * defChoice).
     *
     * @param choiceText specifies the choice text that will be displayed on the dashboard.
     * @param choiceObject specifies the object to be returned if the choice is selected.
     * @param defChoice specifies true to set it the default choice, false otherwise.
     * @param childMenu specifies the next menu to go to when this choice is selected.
     */
    public void addChoice(String choiceText, T choiceObject, boolean defChoice, FtcMenu childMenu)
    {
        addChoiceItem(new ChoiceItem(choiceText, choiceObject, null, childMenu), defChoice);
    }   //addChoice

    /**
     * This method adds a choice without a child menu to the menu (the last menu, a leaf node in the tree). The
     * choices will be displayed in the order of them being added.
     *
     * @param choiceText specifies the choice text that will be displayed on the dashboard.
     * @param choiceObject specifies the object to be returned if the choice is selected.
     * @param defChoice specifies true to set it the default choice, false otherwise.
     */
    public void addChoice(String choiceText, T choiceObject, boolean defChoice)
    {
        addChoiceItem(new ChoiceItem(choiceText, choiceObject, null, null), defChoice);
    }   //addChoice

    /**
     * This method adds a choice item to the menu.
     *
     * @param choiceItem specifies the choice item to add.
     * @param defChoice specifies true to set it the default choice, false otherwise.
     */
    private void addChoiceItem(ChoiceItem choiceItem, boolean defChoice)
    {
        choiceItems.add(choiceItem);
        if (defChoice || currChoice == -1)
        {
            //
            // Either this is the first added choice or the specified default choice in the menu, make it the current
            // choice.
            //
            currChoice = choiceItems.size() - 1;
        }
    }   //addChoiceItem

    /**
     * This method returns the current selected choice item. Every menu has a current choice even if the menu hasn't
     * been displayed and the user hasn't picked a choice. In that case, the current choice is the default selection
     * of the menu which is the first choice in the menu. If the menu is empty, the current choice is null.
     *
     * @return current selected choice, null if menu is empty.
     */
    private ChoiceItem getCurrentChoice()
    {
        return currChoice >= 0 && currChoice < choiceItems.size()? choiceItems.get(currChoice): null;
    }   //getCurrentChoice

    /**
     * This method returns the text of the current choice. Every menu has a current choice even if the menu hasn't
     * been displayed and the user hasn't picked a choice. In that case, the current choice is the default selection
     * of the menu which is the first choice in the menu. If the menu is empty, the current choice is null.
     *
     * @return current selected choice text, null if menu is empty.
     */
    public String getCurrentChoiceText()
    {
        ChoiceItem choiceItem = getCurrentChoice();
        return choiceItem != null? choiceItem.getText(): null;
    }   //getCurrentChoiceText

    /**
     * This method returns the object of the current choice. Every menu has a current choice even if the menu hasn't
     * been displayed and the user hasn't picked a choice. In that case, the current choice is the default selection
     * of the menu which is the first choice in the menu. If the menu is empty, the current choice is null.
     *
     * @return current choice object, null if menu is empty.
     */
    public T getCurrentChoiceObject()
    {
        ChoiceItem choiceItem = getCurrentChoice();
        return choiceItem != null? choiceItem.getObject(): null;
    }   //getCurrentChoiceObject

    //
    // Implements FtcMenu abstract methods.
    //

    /**
     * This method moves the current selection to the previous choice in the menu. If it is already the first choice,
     * it will wraparound back to the last choice.
     */
    @Override
    public void menuUp()
    {
        if (choiceItems.isEmpty())
        {
            currChoice = -1;
        }
        else
        {
            currChoice--;
            if (currChoice < 0)
            {
                currChoice = choiceItems.size() - 1;
            }

            if (currChoice < firstDisplayedChoice)
            {
                //
                // Scroll up.
                //
                firstDisplayedChoice = currChoice;
            }
        }
    }   //menuUp

    /**
     * This method moves the current selection to the next choice in the menu. If it is already the last choice,
     * it will wraparound back to the first choice.
     */
    @Override
    public void menuDown()
    {
        if (choiceItems.isEmpty())
        {
            currChoice = -1;
        }
        else
        {
            currChoice++;
            if (currChoice >= choiceItems.size())
            {
                currChoice = 0;
            }

            int lastDisplayedChoice = Math.min(firstDisplayedChoice + numDashboardLines - 2, choiceItems.size() - 1);
            if (currChoice > lastDisplayedChoice)
            {
                //
                // Scroll down.
                //
                firstDisplayedChoice = currChoice - (numDashboardLines - 2);
            }
        }
    }   //menuDown

    /**
     * This method does nothing in Choice Menu.
     */
    @Override
    public void menuAltUp()
    {
    }   //menuAltUp

    /**
     * This method does nothing in Choice Menu.
     */
    @Override
    public void menuAltDown()
    {
    }   //menuAltDown

    /**
     * This method returns the child menu of the current choice.
     *
     * @return child menu of the current choice.
     */
    @Override
    public FtcMenu getChildMenu()
    {
        ChoiceItem choiceItem = getCurrentChoice();
        return choiceItem != null? choiceItem.getChildMenu(): null;
    }   //getChildMenu

    /**
     * This method displays the menu on the dashboard with the current selection highlighted. The number of choices
     * in the menu may exceed the total number of lines on the dashboard. In that case, it will only display all the
     * choices that will fit on the dashboard. If the user navigates to a choice outside of the dashboard display,
     * the choices will scroll up or down to bring the new selection into the dashboard.
     */
    @Override
    public void displayMenu()
    {
        //
        // Determine the choice of the last display line on the dashboard.
        //
        int lastDisplayedChoice = Math.min(firstDisplayedChoice + numDashboardLines - 2, choiceItems.size() - 1);
        dashboard.clearDisplay();
        dashboard.displayPrintf(0, getTitle());
        //
        // Display all the choices that will fit on the dashboard.
        //
        for (int i = firstDisplayedChoice; i <= lastDisplayedChoice; i++)
        {
            ChoiceItem item = choiceItems.get(i);
            if (i == currChoice)
            {
                dashboard.displayPrintf(
                    i - firstDisplayedChoice + 1,
                    ">>\t" + item.getText() + (item.hasChildMenu()? " ...": ""));
            }
            else
            {
                dashboard.displayPrintf(
                    i - firstDisplayedChoice + 1,
                    item.getText() + (item.hasChildMenu()? " ...": ""));
            }
        }
        dashboard.refreshDisplay();
    }   //displayMenu

}   //class FtcChoiceMenu

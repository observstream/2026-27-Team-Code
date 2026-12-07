package org.firstinspires.ftc.teamcode.mechanisms;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class FeedLogicTest {

    @Test
    public void feedsOnlyWhenRequestedAndAtSpeed() {
        assertTrue(FeedLogic.shouldFeed(true, 1210, 1200));
        assertFalse(FeedLogic.shouldFeed(true, 1200, 1200));
        assertFalse(FeedLogic.shouldFeed(true, 900, 1200));
        assertFalse(FeedLogic.shouldFeed(false, 1300, 1200));
    }
}
